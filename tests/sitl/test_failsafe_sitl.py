"""End-to-end failsafe scenarios: real ArduCopter (SITL) + companion SafetyMonitor.

Each test flies, injects one fault through SITL, and checks that the companion
detects it (after the debounce, not before) and brings the vehicle down safely.
"""

from __future__ import annotations

import time

import pytest

from companion.geo import distance_m, offset
from companion.vehicle import MissionAborted

from .conftest import set_battery, take_off, wait_mode

ALT = 15.0
DEBOUNCE = 3.0
HOME_TOLERANCE_M = 5.0


def fly_out(v, home, north_m=30.0):
    lat, lon = offset(*home, north_m, 0)
    v.goto(lat, lon, ALT, timeout=60)


def landed_near_home(v, home, timeout=180) -> float:
    t = v.wait_for(lambda t: not t.armed, timeout, "landing and disarm")
    return distance_m(*home, t.lat, t.lon)


def failsafe_events(v, since: float):
    """FAILSAFE events newer than `since` (the store is shared by all tests)."""
    return [e.text for e in v.telemetry.events()
            if e.timestamp >= since and e.text.startswith("FAILSAFE")]


def test_low_battery_returns_home(copter, monitor):
    sm = monitor(battery_rtl_percent=25, failsafe_debounce_s=DEBOUNCE)
    home = take_off(copter, ALT)
    fly_out(copter, home)

    set_battery(copter, 20)
    waited = wait_mode(copter, {"RTL"}, timeout=20)

    assert waited >= DEBOUNCE - 0.5, "reacted before the debounce time"
    assert sm.triggered_reason.startswith("battery low")
    d = landed_near_home(copter, home)
    print(f"\nbattery: RTL after {waited:.1f}s, landed {d:.2f} m from home")
    assert d < HOME_TOLERANCE_M


def test_short_battery_dip_is_ignored(copter, monitor):
    # A dip shorter than the debounce (e.g. current spike) must not abort the flight
    sm = monitor(battery_rtl_percent=25, failsafe_debounce_s=DEBOUNCE)
    take_off(copter, ALT)

    set_battery(copter, 20)
    time.sleep(1.0)
    set_battery(copter, 90)
    time.sleep(DEBOUNCE + 2)

    t = copter.telemetry.snapshot()
    assert t.mode == "GUIDED" and t.armed
    assert sm.triggered_reason is None


def test_weak_gps_returns_home(copter, monitor):
    sm = monitor(gps_min_sats=6, failsafe_debounce_s=DEBOUNCE)
    home = take_off(copter, ALT)
    fly_out(copter, home)

    copter.set_param("SIM_GPS1_NUMSATS", 4)
    waited = wait_mode(copter, {"RTL"}, timeout=20)

    assert waited >= DEBOUNCE - 0.5
    assert sm.triggered_reason.startswith("GPS lost")
    d = landed_near_home(copter, home)
    print(f"\nweak GPS: RTL after {waited:.1f}s, landed {d:.2f} m from home")
    assert d < HOME_TOLERANCE_M


def test_total_gps_loss_lands(copter, monitor):
    # Without GPS, RTL is impossible: the companion must command LAND itself,
    # before ArduPilot's own EKF failsafe does (otherwise this proves nothing
    # about the companion)
    monitor(failsafe_debounce_s=DEBOUNCE)
    home = take_off(copter, ALT)
    fly_out(copter, home, north_m=20)

    start = time.time()
    copter.set_param("SIM_GPS1_ENABLE", 0)
    modes = []
    copter.wait_for(lambda t: modes.append(t.mode) or t.mode == "LAND", 60, "LAND")
    waited = time.time() - start
    t = copter.wait_for(lambda t: not t.armed, 180, "landing and disarm")

    events = failsafe_events(copter, since=start)
    log = [e for e in copter.telemetry.events() if e.timestamp >= start]
    companion_land = next((i for i, e in enumerate(log)
                           if e.text == "no GPS fix, LAND commanded"), None)
    fc_failsafe = next((i for i, e in enumerate(log)
                        if e.text.startswith("FC:") and "EKF" in e.text
                        and "ailsafe" in e.text), None)
    print(f"\nGPS loss: LAND after {waited:.1f}s; events: {[e.text for e in log]}")
    assert any("GPS lost" in e for e in events)
    assert "RTL" not in modes, "must not try to fly home without a position fix"
    assert companion_land is not None, "LAND came from ArduPilot, not the companion"
    assert fc_failsafe is None or companion_land < fc_failsafe
    assert not t.armed


def test_geofence_breach_returns_home(copter, monitor):
    fence = 30.0
    sm = monitor(fence_radius_m=fence, failsafe_debounce_s=DEBOUNCE, fence_debounce_s=1.0)
    home = take_off(copter, ALT)

    # Head for a point far outside the fence; the failsafe must stop us
    max_d = 0.0

    def track(t):
        nonlocal max_d
        if t.lat is not None:
            max_d = max(max_d, distance_m(*home, t.lat, t.lon))
        return None  # never abort from here; the failsafe flag does that

    lat, lon = offset(*home, 150, 0)
    with pytest.raises(MissionAborted):
        copter.goto(lat, lon, ALT, guard=track, timeout=90)
    wait_mode(copter, {"RTL"}, timeout=10)
    # Check now: the monitor resets its state once the copter lands and disarms
    assert sm.triggered_reason.startswith("geofence")

    def landed(t):
        track(t)  # keep measuring: the vehicle still brakes after switching to RTL
        return not t.armed

    t = copter.wait_for(landed, 180, "RTL landing")
    d = distance_m(*home, t.lat, t.lon)

    print(f"\ngeofence {fence:.0f} m: max distance {max_d:.1f} m, landed {d:.2f} m from home")
    # Predictive fence: the copter should brake before or right at the fence
    assert max_d < fence + 5
    assert d < HOME_TOLERANCE_M
