"""Companion-side failsafes: lost link / stale data, low battery, GPS loss and
geofence -> RTL (or LAND without a GPS fix).

ArduPilot has its own failsafes; these run on top as an independent second
layer with thresholds the companion controls. The decision logic
(`SafetyMonitor.evaluate`) is pure and unit-tested; `run()` wires it to a
vehicle.

Rules (also in the README):
- each condition acts once per flight; after the pilot takes over, the same
  condition is not re-applied (that would fight the pilot), but a *different*
  one still fires;
- if the vehicle is already in RTL/LAND/SMART_RTL, it is recorded, not re-commanded;
- if both RTL and LAND are rejected, the command is retried on the next check.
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
        # Latest failsafe reason this flight, and the conditions already acted on
        self.triggered_reason: Optional[str] = None
        self.fired: set[str] = set()
        self.last_key: Optional[str] = None
        # Outward velocity from the previous evaluation, to estimate acceleration
        self._prev_v_out: Optional[tuple[float, float]] = None
        self._a_out = 0.0

    def reset(self) -> None:
        self._since.clear()
        self.triggered_reason = None
        self.fired.clear()
        self.last_key = None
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

    def evaluate(self, t: Telemetry, now: float, wall: Optional[float] = None) -> Optional[str]:
        """Return a failsafe reason, or None if everything is fine.

        `now` is a monotonic clock for debouncing; `wall` (default time.time())
        is compared with the telemetry arrival times to detect a dead link.
        Only evaluated while armed: on the ground nothing needs to happen.
        Conditions in `self.fired` are skipped; the one returned is in `last_key`.
        """
        cfg = self.cfg
        self.last_key = None
        if not t.armed:
            self._since.clear()
            self._prev_v_out = None
            return None
        wall = time.time() if wall is None else wall
        self._update_acceleration(t, now)

        def check(key: str, active: bool, debounce: Optional[float] = None) -> bool:
            if key in self.fired:
                return False
            if self._held(key, active, now, debounce):
                self.last_key = key
                return True
            return False

        # Without fresh data every other check below would pass on old values
        stale = self.stale_messages(t, wall)
        if check("link", bool(stale), 0.0):
            return f"link lost: no {', '.join(stale)} for {cfg.link_timeout_s:.0f}+ s"

        low_pct = t.battery_remaining is not None and t.battery_remaining <= cfg.battery_rtl_percent
        low_v = (cfg.battery_rtl_voltage > 0 and t.battery_voltage is not None
                 and t.battery_voltage < cfg.battery_rtl_voltage)
        if check("battery", low_pct or low_v):
            if low_pct:
                return f"battery low ({t.battery_remaining}%)"
            return f"battery low ({t.battery_voltage:.2f} V)"

        gps_bad = (t.gps_fix is None or t.gps_fix < cfg.gps_min_fix
                   or t.gps_sats is None or t.gps_sats < cfg.gps_min_sats)
        if check("gps", gps_bad):
            return f"GPS lost (fix={t.gps_fix}, sats={t.gps_sats})"

        breach = self.fence_breach(t, self._a_out)
        if check("fence", breach is not None, cfg.fence_debounce_s):
            return breach
        return None

    def stale_messages(self, t: Telemetry, wall: float) -> list[str]:
        """Failsafe inputs that stopped arriving. A message never received is not
        "stale" (the FC may not send it): missing battery/home is warned about separately."""
        limit = self.cfg.link_timeout_s
        ages = {"HEARTBEAT": t.last_heartbeat, "GLOBAL_POSITION_INT": t.last_position,
                "GPS_RAW_INT": t.last_gps, "SYS_STATUS": t.last_battery}
        return [name for name, seen in ages.items() if seen > 0 and wall - seen > limit]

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

    def warnings(self, t: Telemetry, home_known: bool) -> list[tuple[str, str]]:
        """(key, text) for failsafes that silently cannot work on this vehicle."""
        cfg = self.cfg
        out = []
        if t.battery_remaining is None and not (cfg.battery_rtl_voltage > 0
                                                and t.battery_voltage is not None):
            out.append(("no-battery", "battery failsafe inactive: FC reports no battery %% "
                        "and no --battery-rtl-voltage is set"))
        if cfg.fence_radius_m > 0 and (t.home_lat is None or t.lat is None):
            out.append(("no-home", "geofence inactive: home or position unknown"))
        elif cfg.fence_radius_m > 0 and not home_known:
            out.append(("home-fallback", "geofence uses the arming point as home "
                        "(no HOME_POSITION from the FC yet)"))
        return out

    def run(self, vehicle, stop: threading.Event, period: float = 0.5) -> None:
        """Loop: evaluate telemetry and command RTL (or LAND) once per condition per flight.

        Never dies on an unexpected error: a dead failsafe thread looks exactly
        like a healthy one from the outside.
        """
        was_armed = False
        armed_since: Optional[float] = None
        warned: set[str] = set()
        pending: Optional[str] = None  # reason whose RTL/LAND command failed: retry
        while not stop.wait(period):
            try:
                t = vehicle.telemetry.snapshot()
                now = time.monotonic()
                if was_armed and not t.armed:
                    # New flight, new chances
                    self.reset()
                    vehicle.failsafe.clear()
                    warned.clear()
                    pending = None
                if t.armed and not was_armed:
                    armed_since = now
                was_armed = t.armed
                if not t.armed:
                    continue

                # Give the FC a few seconds after arming to send home / battery
                if armed_since is not None and now - armed_since > 5.0:
                    home_known = getattr(vehicle.telemetry, "home_known", lambda: True)()
                    for key, text in self.warnings(t, home_known):
                        if key not in warned:
                            warned.add(key)
                            vehicle.telemetry.add_event("warning", text)
                            log.warning(text)

                if pending is not None:
                    if t.mode in SAFE_MODES or self._act(vehicle, t, pending):
                        pending = None
                    continue

                reason = self.evaluate(t, now)
                if reason is None:
                    continue
                self.fired.add(self.last_key)
                self.triggered_reason = reason
                vehicle.failsafe.set()
                vehicle.telemetry.add_event("critical", f"FAILSAFE: {reason}")
                log.warning("FAILSAFE: %s", reason)
                if t.mode in SAFE_MODES:
                    continue
                if not self._act(vehicle, t, reason):
                    pending = reason
            except Exception:
                log.exception("Safety monitor error; continuing")

    def _act(self, vehicle, t: Telemetry, reason: str) -> bool:
        """Command the vehicle down/home. False if every command failed."""
        if (not reason.startswith("link lost")
                and (t.gps_fix is None or t.gps_fix < self.cfg.gps_min_fix)):
            # No position: RTL would fly on a stale estimate. Land where we are.
            return land_here(vehicle, "no GPS fix")
        return return_home(vehicle, reason)


def return_home(vehicle, reason: str) -> bool:
    """RTL, falling back to LAND. False if both were rejected."""
    try:
        vehicle.rtl()
        vehicle.telemetry.add_event("warning", f"RTL commanded ({reason})")
        return True
    except Exception as e:  # e.g. RTL rejected by the FC: fall back to LAND
        log.error("RTL failed (%s); landing instead", e)
        return land_here(vehicle, "RTL failed")


def land_here(vehicle, why: str) -> bool:
    try:
        vehicle.land(wait=False)
        vehicle.telemetry.add_event("warning", f"{why}, LAND commanded")
        return True
    except Exception:
        log.exception("LAND failed")
        vehicle.telemetry.add_event("critical", "LAND failed, will retry")
        return False


def secure_vehicle(vehicle, why: str) -> None:
    """Called when the companion stops controlling a flight (mission error,
    shutdown, crash): a position target in GUIDED has no timeout in ArduPilot,
    so the copter would hover there until its battery runs out. Hand it back
    with RTL unless the pilot or a failsafe already has it."""
    t = vehicle.telemetry.snapshot()
    if not t.armed or t.mode != "GUIDED":
        return
    log.warning("%s while armed in GUIDED: returning home", why)
    vehicle.telemetry.add_event("critical", f"{why}: RTL")
    return_home(vehicle, why)
