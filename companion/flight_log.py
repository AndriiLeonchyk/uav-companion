"""Periodic CSV flight logger."""

from __future__ import annotations

import csv
import threading
from datetime import datetime
from pathlib import Path

from .telemetry import Telemetry

FIELDS = [
    "timestamp", "lat", "lon", "alt_rel", "alt_msl", "heading", "groundspeed",
    "climb", "gps_fix", "gps_sats", "battery_voltage", "battery_current",
    "battery_remaining", "mode", "armed",
]


class FlightLogger:
    def __init__(self, log_dir: str | Path, rate_hz: float = 2.0):
        self.dir = Path(log_dir)
        self.period = 1.0 / rate_hz
        self.path: Path | None = None

    def open(self) -> Path:
        self.dir.mkdir(parents=True, exist_ok=True)
        self.path = self.dir / f"flight_{datetime.now():%Y%m%d_%H%M%S}.csv"
        self._f = self.path.open("w", newline="")
        self._w = csv.DictWriter(self._f, fieldnames=FIELDS, extrasaction="ignore")
        self._w.writeheader()
        return self.path

    def write(self, t: Telemetry) -> None:
        row = t.to_dict()
        row["armed"] = int(t.armed)
        self._w.writerow({k: ("" if row[k] is None else row[k]) for k in FIELDS})
        self._f.flush()  # a crash mid-flight must not lose the log

    def close(self) -> None:
        if self.path is not None:
            self._f.close()

    def run(self, store, stop: threading.Event) -> None:
        self.open()
        try:
            while not stop.wait(self.period):
                t = store.snapshot()
                if t.timestamp:  # skip until first telemetry arrives
                    self.write(t)
        finally:
            self.close()
