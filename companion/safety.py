"""Companion-side failsafes: low battery, GPS loss and geofence -> RTL.

ArduPilot has its own failsafes; these run on top as an independent second
layer with thresholds the companion controls. The decision logic
(`SafetyMonitor.evaluate`) is pure and unit-tested; `run()` wires it to a
vehicle.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Optional

from .config import Config
from .geo import distance_m
from .telemetry import Telemetry

log = logging.getLogger(__name__)

# Modes in which the vehicle is already heading home / down: don't interfere
SAFE_MODES = {"RTL", "LAND", "SMART_RTL"}


class SafetyMonitor:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self._since: dict[str, float] = {}
        self.triggered_reason: Optional[str] = None

    def reset(self) -> None:
        self._since.clear()
        self.triggered_reason = None

    def _held(self, key: str, active: bool, now: float) -> bool:
        """True once `active` has been continuously true for the debounce time."""
        if not active:
            self._since.pop(key, None)
            return False
        start = self._since.setdefault(key, now)
        return now - start >= self.cfg.failsafe_debounce_s

    def evaluate(self, t: Telemetry, now: float) -> Optional[str]:
        """Return a failsafe reason, or None if everything is fine.

        Only evaluated while armed: on the ground nothing needs to happen.
        """
        cfg = self.cfg
        if not t.armed:
            self._since.clear()
            return None

        low_pct = t.battery_remaining is not None and t.battery_remaining <= cfg.battery_rtl_percent
        low_v = (cfg.battery_rtl_voltage > 0 and t.battery_voltage is not None
                 and t.battery_voltage < cfg.battery_rtl_voltage)
        if self._held("battery", low_pct or low_v, now):
            if low_pct:
                return f"battery low ({t.battery_remaining}%)"
            return f"battery low ({t.battery_voltage:.2f} V)"

        gps_bad = (t.gps_fix is None or t.gps_fix < cfg.gps_min_fix
                   or t.gps_sats is None or t.gps_sats < cfg.gps_min_sats)
        if self._held("gps", gps_bad, now):
            return f"GPS lost (fix={t.gps_fix}, sats={t.gps_sats})"

        breach = self.fence_breach(t)
        if self._held("fence", breach is not None, now):
            return breach
        return None

    def fence_breach(self, t: Telemetry) -> Optional[str]:
        cfg = self.cfg
        if cfg.fence_max_alt_m > 0 and t.alt_rel is not None and t.alt_rel > cfg.fence_max_alt_m:
            return f"geofence: altitude {t.alt_rel:.1f} m > {cfg.fence_max_alt_m:.0f} m"
        if (cfg.fence_radius_m > 0 and t.home_lat is not None and t.lat is not None):
            d = distance_m(t.home_lat, t.home_lon, t.lat, t.lon)
            if d > cfg.fence_radius_m:
                return f"geofence: {d:.0f} m from home > {cfg.fence_radius_m:.0f} m"
        return None

    # --- runtime wiring ----------------------------------------------------------

    def run(self, vehicle, stop: threading.Event, period: float = 0.5) -> None:
        """Loop: evaluate telemetry and command RTL (or LAND) once per flight."""
        was_armed = False
        while not stop.wait(period):
            t = vehicle.telemetry.snapshot()
            if was_armed and not t.armed:
                # New flight, new chances
                self.reset()
                vehicle.failsafe.clear()
            was_armed = t.armed

            if self.triggered_reason:
                continue
            reason = self.evaluate(t, time.monotonic())
            if reason is None:
                continue
            self.triggered_reason = reason
            vehicle.failsafe.set()
            vehicle.telemetry.add_event("critical", f"FAILSAFE: {reason}")
            log.warning("FAILSAFE: %s", reason)
            if t.mode in SAFE_MODES:
                continue
            self._return_home(vehicle, reason)

    @staticmethod
    def _return_home(vehicle, reason: str) -> None:
        try:
            vehicle.rtl()
            vehicle.telemetry.add_event("warning", "RTL commanded")
        except Exception as e:  # RTL needs a position fix; fall back to LAND
            log.error("RTL failed (%s); landing instead", e)
            try:
                vehicle.land(wait=False)
                vehicle.telemetry.add_event("warning", "RTL failed, LAND commanded")
            except Exception:
                log.exception("LAND failed too")
                vehicle.telemetry.add_event("critical", "RTL and LAND both failed")
