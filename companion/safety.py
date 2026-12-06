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
from .geo import distance_m, ne_offset_m
from .telemetry import Telemetry

log = logging.getLogger(__name__)

# Modes in which the vehicle is already heading home / down: don't interfere
SAFE_MODES = {"RTL", "LAND", "SMART_RTL"}


class SafetyMonitor:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self._since: dict[str, float] = {}
        self.triggered_reason: Optional[str] = None
        # Outward velocity from the previous evaluation, to estimate acceleration
        self._prev_v_out: Optional[tuple[float, float]] = None
        self._a_out = 0.0

    def reset(self) -> None:
        self._since.clear()
        self.triggered_reason = None
        self._prev_v_out = None
        self._a_out = 0.0

    def _held(self, key: str, active: bool, now: float,
              debounce: Optional[float] = None) -> bool:
        """True once `active` has been continuously true for the debounce time."""
        if not active:
            self._since.pop(key, None)
            return False
        start = self._since.setdefault(key, now)
        hold = self.cfg.failsafe_debounce_s if debounce is None else debounce
        return now - start >= hold

    def evaluate(self, t: Telemetry, now: float) -> Optional[str]:
        """Return a failsafe reason, or None if everything is fine.

        Only evaluated while armed: on the ground nothing needs to happen.
        """
        cfg = self.cfg
        if not t.armed:
            self._since.clear()
            self._prev_v_out = None
            return None
        self._update_acceleration(t, now)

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

        breach = self.fence_breach(t, self._a_out)
        if self._held("fence", breach is not None, now, self.cfg.fence_debounce_s):
            return breach
        return None

    def _update_acceleration(self, t: Telemetry, now: float) -> None:
        """Smoothed outward acceleration (m/s^2, >= 0) from successive samples."""
        v = self.outward_speed(t)
        if v is None:
            self._prev_v_out = None
            return
        if self._prev_v_out is not None:
            v0, t0 = self._prev_v_out
            if now - t0 >= 0.2:
                a = (v - v0) / (now - t0)
                # Low-pass filter: telemetry velocity is noisy on a real vehicle
                self._a_out = 0.5 * self._a_out + 0.5 * max(0.0, min(a, 10.0))
                self._prev_v_out = (v, now)
            return
        self._prev_v_out = (v, now)

    @staticmethod
    def outward_speed(t: Telemetry) -> Optional[float]:
        """Velocity component pointing away from home (m/s); None if unknown."""
        if None in (t.vn, t.ve, t.lat, t.home_lat):
            return None
        north, east = ne_offset_m(t.home_lat, t.home_lon, t.lat, t.lon)
        d = (north ** 2 + east ** 2) ** 0.5
        if d < 1.0:
            return None
        return (t.vn * north + t.ve * east) / d

    def fence_breach(self, t: Telemetry, accel: float = 0.0) -> Optional[str]:
        cfg = self.cfg
        if cfg.fence_max_alt_m > 0 and t.alt_rel is not None and t.alt_rel > cfg.fence_max_alt_m:
            return f"geofence: altitude {t.alt_rel:.1f} m > {cfg.fence_max_alt_m:.0f} m"
        if (cfg.fence_radius_m > 0 and t.home_lat is not None and t.lat is not None):
            d = distance_m(t.home_lat, t.home_lon, t.lat, t.lon)
            if d > cfg.fence_radius_m:
                return f"geofence: {d:.0f} m from home > {cfg.fence_radius_m:.0f} m"
            stop = self.stopping_distance(t, d, accel)
            if stop > cfg.fence_radius_m:
                return (f"geofence: would stop {stop:.0f} m from home > "
                        f"{cfg.fence_radius_m:.0f} m (now {d:.0f} m)")
        return None

    def stopping_distance(self, t: Telemetry, d: float, accel: float = 0.0) -> float:
        """Distance from home where the copter would stop if we reacted now.

        Only motion away from home counts: flying towards home near the fence
        is fine. During the reaction time the copter keeps its current outward
        acceleration, then brakes at fence_brake_decel_mss.
        """
        v = self.outward_speed(t)
        if v is None or v <= 0:
            return d
        cfg = self.cfg
        tr = cfg.fence_reaction_s
        v_brake = v + accel * tr
        return d + v * tr + 0.5 * accel * tr ** 2 + v_brake ** 2 / (2 * cfg.fence_brake_decel_mss)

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
            if t.gps_fix is None or t.gps_fix < 3:
                # No position: RTL would fly on a stale estimate. Land where we are.
                self._land_here(vehicle, "no GPS fix")
            else:
                self._return_home(vehicle, reason)

    @classmethod
    def _return_home(cls, vehicle, reason: str) -> None:
        try:
            vehicle.rtl()
            vehicle.telemetry.add_event("warning", "RTL commanded")
        except Exception as e:  # e.g. RTL rejected by the FC: fall back to LAND
            log.error("RTL failed (%s); landing instead", e)
            cls._land_here(vehicle, "RTL failed")

    @staticmethod
    def _land_here(vehicle, why: str) -> None:
        try:
            vehicle.land(wait=False)
            vehicle.telemetry.add_event("warning", f"{why}, LAND commanded")
        except Exception:
            log.exception("LAND failed")
            vehicle.telemetry.add_event("critical", "LAND failed")
