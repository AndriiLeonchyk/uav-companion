import json
import threading

import pytest

from companion.mission import Mission, MissionRunner, Waypoint, load_mission
from companion.vehicle import MissionAborted

from .conftest import flying


def test_load_mission_defaults(tmp_path):
    p = tmp_path / "m.json"
    p.write_text(json.dumps({"takeoff_alt": 12,
                             "waypoints": [{"lat": 50, "lon": 30}, {"lat": 50.1, "lon": 30, "alt": 20}]}))
    m = load_mission(p)
    assert m.takeoff_alt == 12 and m.end == "land"
    assert m.waypoints == [Waypoint(50, 30, 12), Waypoint(50.1, 30, 20)]


@pytest.mark.parametrize("data", [
    {"takeoff_alt": -1},
    {"end": "crash"},
    {"waypoints": [{"lat": 95, "lon": 30}]},
    {"waypoints": [{"lat": 50, "lon": 30, "alt": 0}]},   # would fly into the ground
    {"waypoints": [{"lat": 50, "lon": 30, "alt": -5}]},
])
def test_load_mission_rejects_bad_input(tmp_path, data):
    p = tmp_path / "m.json"
    p.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        load_mission(p)


def test_sample_mission_loads():
    m = load_mission("missions/sitl_square.json")
    assert len(m.waypoints) == 4


class ScriptedVehicle:
    """Records commands; goto() can simulate a failsafe firing mid-flight."""

    def __init__(self, failsafe_at_wp=None):
        from companion.telemetry import TelemetryStore
        self.telemetry = TelemetryStore()
        self.failsafe = threading.Event()
        self.calls = []
        self.failsafe_at_wp = failsafe_at_wp

    def wait_for(self, pred, timeout, what, guard=None):
        return flying()

    def set_mode(self, m): self.calls.append(("mode", m))
    def arm(self): self.calls.append(("arm",))
    def takeoff(self, alt, guard=None): self.calls.append(("takeoff", alt))
    def land(self): self.calls.append(("land",))
    def rtl(self): self.calls.append(("rtl",))

    def goto(self, lat, lon, alt, guard=None):
        n = sum(1 for c in self.calls if c[0] == "goto") + 1
        self.calls.append(("goto", lat, lon, alt))
        if n == self.failsafe_at_wp:
            raise MissionAborted("failsafe triggered")


def test_mission_runs_all_steps_in_order():
    v = ScriptedVehicle()
    mission = Mission(10, [Waypoint(1, 2, 10), Waypoint(3, 4, 15)], "land")
    assert MissionRunner(v).run(mission) is True
    assert v.calls == [("mode", "GUIDED"), ("arm",), ("takeoff", 10),
                       ("goto", 1, 2, 10), ("goto", 3, 4, 15), ("land",)]


def test_mission_stops_on_failsafe():
    v = ScriptedVehicle(failsafe_at_wp=1)
    mission = Mission(10, [Waypoint(1, 2, 10), Waypoint(3, 4, 15)], "land")
    assert MissionRunner(v).run(mission) is False
    assert ("land",) not in v.calls  # the failsafe owns the vehicle now
    assert sum(c[0] == "goto" for c in v.calls) == 1


def test_guard_detects_pilot_takeover():
    r = MissionRunner(ScriptedVehicle())
    assert r._guard(flying()) is None
    assert "LOITER" in r._guard(flying(mode="LOITER"))
    assert r._guard(flying(armed=False)) == "vehicle disarmed"


def test_mission_error_while_flying_hands_vehicle_back():
    # e.g. a waypoint timeout: the copter must not keep hovering in GUIDED
    v = ScriptedVehicle()
    v.telemetry.snapshot = lambda: flying(mode="GUIDED")

    def goto(*a, **kw):
        raise TimeoutError("Timed out waiting for waypoint")
    v.goto = goto
    with pytest.raises(TimeoutError):
        MissionRunner(v).run(Mission(10, [Waypoint(1, 2, 10)], "land"))
    assert v.calls[-1] == ("rtl",)


def test_mission_outside_fence_rejected_before_arming():
    from companion.config import Config
    from companion.geo import offset
    v = ScriptedVehicle()
    v.cfg = Config(fence_radius_m=50, fence_max_alt_m=30)
    far = Waypoint(*offset(50.0, 30.0, 80, 0), 10)
    with pytest.raises(ValueError, match="fence"):
        MissionRunner(v).run(Mission(10, [far], "land"))
    with pytest.raises(ValueError, match="altitude"):
        MissionRunner(v).run(Mission(40, [], "land"))
    assert ("arm",) not in v.calls
