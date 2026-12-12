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


def test_fence_reacts_faster_than_battery(cfg):
    # Found in SITL: a 3 s debounce let the copter fly 55 m past a 30 m fence
    cfg.failsafe_debounce_s, cfg.fence_debounce_s, cfg.fence_radius_m = 3.0, 1.0, 100
    lat, lon = offset(50.0, 30.0, 120, 0)
    m = SafetyMonitor(cfg)
    t = flying(lat=lat, lon=lon)
    assert m.evaluate(t, 0.0) is None
    assert m.evaluate(t, 0.5) is None
    assert "from home" in m.evaluate(t, 1.0)


def test_fence_predicts_overshoot_when_flying_out_fast(cfg):
    # 80 m out, 10 m/s outwards: 80 + 10*1.5 + 100/5 = 115 m > 100 m fence
    cfg.fence_radius_m = 100
    lat, lon = offset(50.0, 30.0, 80, 0)
    m = SafetyMonitor(cfg)
    reason = m.fence_breach(flying(lat=lat, lon=lon, vn=10.0, ve=0.0))
    assert reason is not None and "would stop 115 m" in reason


def test_fence_ignores_speed_towards_home(cfg):
    cfg.fence_radius_m = 100
    lat, lon = offset(50.0, 30.0, 95, 0)
    assert SafetyMonitor(cfg).fence_breach(flying(lat=lat, lon=lon, vn=-10.0, ve=0.0)) is None


def test_fence_slow_drift_inside_is_fine(cfg):
    cfg.fence_radius_m = 100
    lat, lon = offset(50.0, 30.0, 80, 0)
    # 80 + 1*1.5 + 1/5 = 81.7 m
    assert SafetyMonitor(cfg).fence_breach(flying(lat=lat, lon=lon, vn=1.0, ve=0.0)) is None


def test_fence_accounts_for_acceleration(cfg):
    # Found in SITL: triggering on current speed while the copter was still
    # accelerating left it 8 m outside the fence
    cfg.fence_radius_m = 100
    lat, lon = offset(50.0, 30.0, 70, 0)
    t = flying(lat=lat, lon=lon, vn=7.0, ve=0.0)
    m = SafetyMonitor(cfg)
    assert m.fence_breach(t) is None                # 70 + 10.5 + 9.8 = 90.3 m
    assert "would stop" in m.fence_breach(t, accel=2.5)  # v_brake 10.75 m/s -> 105.4 m


def test_acceleration_estimated_from_velocity_samples(cfg):
    m = SafetyMonitor(cfg)
    lat, lon = offset(50.0, 30.0, 20, 0)
    for i in range(8):
        m.evaluate(flying(lat=lat, lon=lon, vn=2.0 + 2.5 * i * 0.5, ve=0.0), i * 0.5)
    assert 2.0 < m._a_out <= 2.5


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
    v = FakeVehicle(flying(battery_remaining=5), rtl_fails=True)
    m = SafetyMonitor(cfg)
    assert _run_until(m, v, lambda: "LAND" in v.commands)
    assert v.commands == ["RTL", "LAND"]


def test_run_does_not_override_land_mode(cfg):
    cfg.failsafe_debounce_s = 0.0
    v = FakeVehicle(flying(mode="LAND", battery_remaining=5))
    m = SafetyMonitor(cfg)
    assert _run_until(m, v, v.failsafe.is_set)
    assert v.commands == []


def test_run_lands_directly_without_gps_fix(cfg):
    # Found in SITL: FC accepted RTL on a stale estimate after GPS loss
    cfg.failsafe_debounce_s = 0.0
    v = FakeVehicle(flying(gps_fix=1, gps_sats=3))
    m = SafetyMonitor(cfg)
    assert _run_until(m, v, lambda: v.commands)
    assert v.commands == ["LAND"]


def test_run_weak_gps_with_fix_still_returns_home(cfg):
    cfg.failsafe_debounce_s = 0.0
    v = FakeVehicle(flying(gps_fix=3, gps_sats=4))
    m = SafetyMonitor(cfg)
    assert _run_until(m, v, lambda: v.commands)
    assert v.commands == ["RTL"]


# --- link loss / stale data --------------------------------------------------

def test_lost_heartbeat_is_a_failsafe(cfg):
    m = SafetyMonitor(cfg)
    t = flying(last_heartbeat=100.0)
    assert m.evaluate(t, 0, wall=102.0) is None
    assert m.evaluate(t, 1, wall=104.0).startswith("link lost: no HEARTBEAT")


def test_stale_gps_with_live_heartbeat_is_a_failsafe(cfg):
    # GPS_RAW_INT stopped: its last values (fix=3, 12 sats) must not count as healthy
    m = SafetyMonitor(cfg)
    t = flying(last_heartbeat=110.0, last_gps=100.0)
    assert "GPS_RAW_INT" in m.evaluate(t, 0, wall=110.0)


def test_message_never_received_is_not_stale(cfg):
    m = SafetyMonitor(cfg)
    assert m.stale_messages(flying(last_heartbeat=99.0), wall=100.0) == []


# --- once per condition, retries, warnings -----------------------------------

def test_other_condition_still_fires_after_pilot_takeover(cfg):
    m = SafetyMonitor(cfg)
    cfg.fence_radius_m = 30
    lat, lon = offset(50.0, 30.0, 40, 0)
    out = flying(lat=lat, lon=lon)
    m.evaluate(out, 0)
    assert "geofence" in m.evaluate(out, 1)
    m.fired.add(m.last_key)
    # Pilot flies back by hand from outside the fence: no fighting over the fence
    assert m.evaluate(out, 10) is None
    # ... but a low battery is a new reason and must still act
    low = flying(lat=lat, lon=lon, battery_remaining=5)
    m.evaluate(low, 11)
    assert "battery" in m.evaluate(low, 13)


def test_run_retries_when_rtl_and_land_both_fail(cfg):
    cfg.failsafe_debounce_s = 0.0
    v = FakeVehicle(flying(battery_remaining=5), rtl_fails=True)
    fails = {"n": 2}

    def land(wait=True):
        v.commands.append("LAND")
        if fails["n"]:
            fails["n"] -= 1
            raise RuntimeError("LAND rejected")
    v.land = land
    m = SafetyMonitor(cfg)
    assert _run_until(m, v, lambda: v.commands.count("LAND") >= 3)
    assert any("FAILSAFE" in e.text for e in v.telemetry.events())


def test_run_uses_configured_min_fix_for_land_decision(cfg):
    cfg.failsafe_debounce_s = 0.0
    cfg.gps_min_fix = 4  # require RTK-ish fix: plain 3D counts as "no usable fix"
    v = FakeVehicle(flying(gps_fix=3))
    assert _run_until(SafetyMonitor(cfg), v, lambda: v.commands)
    assert v.commands == ["LAND"]


def test_run_survives_unexpected_errors(cfg):
    cfg.failsafe_debounce_s = 0.0
    v = FakeVehicle(flying(battery_remaining=5))
    good = v.telemetry.snapshot
    calls = {"n": 0}

    def flaky():
        calls["n"] += 1
        if calls["n"] <= 3:
            raise ValueError("corrupt telemetry")
        return good()
    v.telemetry.snapshot = flaky
    assert _run_until(SafetyMonitor(cfg), v, lambda: v.commands)


def test_warns_when_battery_or_fence_cannot_work(cfg):
    cfg.fence_radius_m = 100
    m = SafetyMonitor(cfg)
    keys = [k for k, _ in m.warnings(flying(battery_remaining=None, home_lat=None), True)]
    assert keys == ["no-battery", "no-home"]
    cfg.battery_rtl_voltage = 14.0
    assert [k for k, _ in m.warnings(flying(battery_remaining=None), False)] == ["home-fallback"]
