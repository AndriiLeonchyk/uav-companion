"""Fixtures for failsafe tests against a running ArduPilot SITL.

Start SITL without MAVProxy (the test is the only client on the TCP port):

    Tools/autotest/sim_vehicle.py -v ArduCopter --no-rebuild --no-mavproxy

then run:

    UAV_SITL=tcp:127.0.0.1:5760 pytest tests/sitl -v

Add UAV_DASHBOARD=8080 to watch the flights live at http://localhost:8080.

Without UAV_SITL these tests are skipped, so plain `pytest` stays fast.
"""

from __future__ import annotations

import os
import threading
import time

import pytest
from pymavlink import mavutil

from companion.config import Config
from companion.safety import SafetyMonitor
from companion.vehicle import Vehicle

mavlink = mavutil.mavlink

SITL = os.environ.get("UAV_SITL")
DASHBOARD_PORT = os.environ.get("UAV_DASHBOARD")


def pytest_collection_modifyitems(config, items):
    for item in items:
        if "tests/sitl" in str(item.fspath).replace("\\", "/"):
            item.add_marker(pytest.mark.sitl)
            if not SITL:
                item.add_marker(pytest.mark.skip(reason="set UAV_SITL=tcp:127.0.0.1:5760"))


def gps_healthy(t) -> bool:
    return (t.gps_fix or 0) >= 3 and (t.gps_sats or 0) >= 6 and t.lat is not None


def set_battery(v: Vehicle, percent: float) -> None:
    # param1: battery bitmask (bit 0 = first battery), param2: remaining %
    v.command_long(mavlink.MAV_CMD_BATTERY_RESET, 1, percent)


def restore(v: Vehicle) -> None:
    """Bring SITL back to a healthy, landed state for the next test."""
    if v.telemetry.snapshot().armed:
        v.land(wait=True, timeout=180)
    v.set_param("SIM_GPS1_ENABLE", 1)
    v.set_param("SIM_GPS1_NUMSATS", 10)
    set_battery(v, 100)
    v.wait_for(lambda t: (t.battery_remaining or 0) >= 99, 10, "battery reset to 100%")
    v.wait_for(gps_healthy, 120, "healthy GPS")
    v.failsafe.clear()


@pytest.fixture(scope="session")
def sitl_vehicle():
    v = Vehicle(Config(connection=SITL))
    v.connect(timeout=60)
    v.wait_for(lambda t: t.mode is not None, 10, "first heartbeat")
    if DASHBOARD_PORT:
        from companion.dashboard import create_app

        app = create_app(v.telemetry)
        threading.Thread(target=app.run, daemon=True, name="dashboard",
                         kwargs=dict(host="127.0.0.1", port=int(DASHBOARD_PORT),
                                     use_reloader=False, threaded=True)).start()
    yield v
    v.close()


@pytest.fixture
def copter(sitl_vehicle):
    restore(sitl_vehicle)
    yield sitl_vehicle
    restore(sitl_vehicle)


@pytest.fixture
def monitor(copter):
    """Start the companion's SafetyMonitor with test-specific thresholds."""
    running = []

    def start(**overrides) -> SafetyMonitor:
        sm = SafetyMonitor(Config(**overrides))
        stop = threading.Event()
        th = threading.Thread(target=sm.run, args=(copter, stop), daemon=True)
        th.start()
        running.append((stop, th))
        return sm

    yield start
    for stop, th in running:
        stop.set()
        th.join(timeout=2)


def take_off(v: Vehicle, alt: float = 15.0) -> tuple[float, float]:
    """GUIDED, arm, climb; return home (lat, lon)."""
    v.set_mode("GUIDED")
    v.arm(timeout=120)
    v.takeoff(alt)
    t = v.wait_for(lambda t: t.home_lat is not None, 10, "home position")
    return t.home_lat, t.home_lon


def wait_mode(v: Vehicle, modes: set[str], timeout: float) -> float:
    """Wait for one of `modes`; return seconds waited."""
    t0 = time.monotonic()
    v.wait_for(lambda t: t.mode in modes, timeout, f"mode in {sorted(modes)}")
    return time.monotonic() - t0
