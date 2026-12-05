import threading

from companion.geo import offset
from companion.safety import SafetyMonitor
from companion.telemetry import TelemetryStore

from .conftest import flying


def test_healthy_flight_no_failsafe(cfg):
    m = SafetyMonitor(cfg)
    for now in range(10):
        assert m.evaluate(flying(), now) is None


def test_low_battery_triggers_after_debounce(cfg):
    m = SafetyMonitor(cfg)
    t = flying(battery_remaining=20)
    assert m.evaluate(t, 0.0) is None
    assert m.evaluate(t, 1.0) is None
    assert "battery low (20%)" in m.evaluate(t, 2.0)


def test_battery_glitch_shorter_than_debounce_ignored(cfg):
    m = SafetyMonitor(cfg)
    m.evaluate(flying(battery_remaining=10), 0.0)
    m.evaluate(flying(), 1.0)  # recovered
    assert m.evaluate(flying(battery_remaining=10), 2.5) is None


def test_low_voltage_when_enabled(cfg):
    cfg.battery_rtl_voltage = 10.5
    m = SafetyMonitor(cfg)
    t = flying(battery_remaining=None, battery_voltage=10.2)
    m.evaluate(t, 0)
    assert "10.20 V" in m.evaluate(t, 3)


def test_gps_loss_triggers(cfg):
    m = SafetyMonitor(cfg)
    t = flying(gps_fix=1, gps_sats=3)
    m.evaluate(t, 0)
    assert m.evaluate(t, 2).startswith("GPS lost")


def test_too_few_satellites_counts_as_gps_loss(cfg):
    m = SafetyMonitor(cfg)
    t = flying(gps_sats=4)
    m.evaluate(t, 0)
    assert m.evaluate(t, 2) is not None


def test_nothing_happens_on_the_ground(cfg):
    m = SafetyMonitor(cfg)
    t = flying(armed=False, battery_remaining=5, gps_fix=0)
    for now in range(10):
        assert m.evaluate(t, now) is None


def test_fence_radius(cfg):
    cfg.fence_radius_m = 100
    m = SafetyMonitor(cfg)
    lat, lon = offset(50.0, 30.0, 120, 0)
    t = flying(lat=lat, lon=lon)
    m.evaluate(t, 0)
    assert "from home" in m.evaluate(t, 2)
    inside = flying(lat=offset(50.0, 30.0, 80, 0)[0])
    assert SafetyMonitor(cfg).fence_breach(inside) is None


def test_fence_altitude(cfg):
    cfg.fence_max_alt_m = 50
    assert "altitude" in SafetyMonitor(cfg).fence_breach(flying(alt_rel=60))
    assert SafetyMonitor(cfg).fence_breach(flying(alt_rel=40)) is None


class FakeVehicle:
    def __init__(self, t, rtl_fails=False):
        self.telemetry = TelemetryStore()
        self.telemetry.snapshot = lambda: t
        self.failsafe = threading.Event()
        self.rtl_fails = rtl_fails
        self.commands = []

    def rtl(self):
        self.commands.append("RTL")
        if self.rtl_fails:
            raise RuntimeError("mode change rejected")

    def land(self, wait=True):
        self.commands.append("LAND")


def _run_until(m, v, cond, timeout=3.0):
    stop = threading.Event()
    th = threading.Thread(target=m.run, args=(v, stop), kwargs={"period": 0.01})
    th.start()
    try:
        ok = False
        for _ in range(int(timeout / 0.01)):
            if cond():
                ok = True
                break
            stop.wait(0.01)
    finally:
        stop.set()
        th.join()
    return ok


def test_run_commands_rtl_once(cfg):
    cfg.failsafe_debounce_s = 0.0
    v = FakeVehicle(flying(battery_remaining=5))
    m = SafetyMonitor(cfg)
    assert _run_until(m, v, lambda: v.commands)
    # more cycles with the condition still active must not resend RTL
    _run_until(m, v, lambda: False, timeout=0.2)
    assert v.commands == ["RTL"]
    assert v.failsafe.is_set()
    assert any("FAILSAFE" in e.text for e in v.telemetry.events())


def test_run_falls_back_to_land_when_rtl_rejected(cfg):
    cfg.failsafe_debounce_s = 0.0
    v = FakeVehicle(flying(gps_fix=0), rtl_fails=True)
    m = SafetyMonitor(cfg)
    assert _run_until(m, v, lambda: "LAND" in v.commands)
    assert v.commands == ["RTL", "LAND"]


def test_run_does_not_override_land_mode(cfg):
    cfg.failsafe_debounce_s = 0.0
    v = FakeVehicle(flying(mode="LAND", battery_remaining=5))
    m = SafetyMonitor(cfg)
    assert _run_until(m, v, v.failsafe.is_set)
    assert v.commands == []
