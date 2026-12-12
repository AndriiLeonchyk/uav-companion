"""Periodic CSV flight logger."""

from __future__ import annotations

import csv
import logging
import os
import threading
import time
from datetime import datetime
from pathlib import Path

from .telemetry import Telemetry

log = logging.getLogger(__name__)

FIELDS = [
    "timestamp", "lat", "lon", "alt_rel", "alt_msl", "heading", "groundspeed",
    "climb", "vn", "ve", "gps_fix", "gps_sats", "battery_voltage", "battery_current",
    "battery_remaining", "mode", "armed", "home_lat", "home_lon", "link_age",
]


class FlightLogger:
    def __init__(self, log_dir: str | Path, rate_hz: float = 2.0, keep: int = 0,
                 fsync_s: float = 1.0):
        self.dir = Path(log_dir)
        self.period = 1.0 / rate_hz
        self.keep = keep
        self.fsync_s = fsync_s
        self.path: Path | None = None
        self._last_sync = 0.0

    def open(self) -> Path:
        self.dir.mkdir(parents=True, exist_ok=True)
        self._prune()
        self.path = self.dir / f"flight_{datetime.now():%Y%m%d_%H%M%S}.csv"
        self._f = self.path.open("w", newline="")
        self._w = csv.DictWriter(self._f, fieldnames=FIELDS, extrasaction="ignore")
        self._w.writeheader()
        return self.path

    def _prune(self) -> None:
        """Keep the newest `keep - 1` logs so the new one makes `keep` (an SD card fills up)."""
        if self.keep <= 0:
            return
        old = sorted(self.dir.glob("flight_*.csv"))
        for f in old[:max(0, len(old) - (self.keep - 1))]:
            f.unlink(missing_ok=True)

    def write(self, t: Telemetry) -> None:
        row = t.to_dict()
        row["armed"] = int(t.armed)
        row["link_age"] = round(t.timestamp - t.last_heartbeat, 2) if t.last_heartbeat else None
        self._w.writerow({k: ("" if row[k] is None else row[k]) for k in FIELDS})
        self._f.flush()  # a crash mid-flight must not lose the log
        now = time.monotonic()
        if now - self._last_sync >= self.fsync_s:
            # flush() only reaches the OS; a pulled battery loses its page cache
            os.fsync(self._f.fileno())
            self._last_sync = now

    def close(self) -> None:
        if self.path is not None:
            self._f.close()

    def run(self, store, stop: threading.Event) -> None:
        self.open()
        failing = False
        try:
            while not stop.wait(self.period):
                t = store.snapshot()
                if not t.timestamp:  # skip until first telemetry arrives
                    continue
                try:
                    self.write(t)
                    failing = False
                except OSError as e:  # disk full, SD card error: keep the service up
                    if not failing:
                        log.error("Flight log write failed: %s", e)
                        store.add_event("warning", f"Flight log write failed: {e}")
                    failing = True
        finally:
            self.close()
