from pymavlink.dialects.v20 import ardupilotmega as mavlink

from companion.telemetry import TelemetryStore

from .conftest import heartbeat, msg


def test_heartbeat_sets_mode_and_armed():
    s = TelemetryStore()
    s.update(heartbeat("GUIDED", armed=True), now=100)
    t = s.snapshot()
    assert t.mode == "GUIDED"
    assert t.armed is True
    assert t.last_heartbeat == 100


def test_heartbeat_from_gcs_or_other_system_ignored():
    s = TelemetryStore(target_system=1)
    s.update(heartbeat("RTL", armed=True, mav_type=mavlink.MAV_TYPE_GCS))
    s.update(heartbeat("RTL", armed=True, src=7))
    assert s.snapshot().mode is None
    assert s.snapshot().armed is False


def test_global_position_scaling():
    s = TelemetryStore()
    s.update(msg(mavlink.MAVLink_global_position_int_message(
        0, 503_000_000, 304_000_000, 250_500, 12_345, 0, 0, 0, 9000)))
    t = s.snapshot()
    assert t.lat == 50.3 and t.lon == 30.4
    assert t.alt_msl == 250.5 and t.alt_rel == 12.345
    assert t.heading == 90.0


def test_zero_position_before_fix_is_unknown():
    # Found in SITL: before EKF has a position, GLOBAL_POSITION_INT reports 0,0
    s = TelemetryStore()
    s.update(msg(mavlink.MAVLink_global_position_int_message(0, 0, 0, 0, 0, 0, 0, 0, 65535)))
    t = s.snapshot()
    assert t.lat is None and t.lon is None


def test_sys_status_unknown_values_become_none():
    s = TelemetryStore()
    s.update(msg(mavlink.MAVLink_sys_status_message(
        0, 0, 0, 0, 65535, -1, -1, 0, 0, 0, 0, 0, 0)))
    t = s.snapshot()
    assert t.battery_voltage is None
    assert t.battery_current is None
    assert t.battery_remaining is None


def test_sys_status_values():
    s = TelemetryStore()
    s.update(msg(mavlink.MAVLink_sys_status_message(
        0, 0, 0, 0, 12_600, 1_550, 76, 0, 0, 0, 0, 0, 0)))
    t = s.snapshot()
    assert t.battery_voltage == 12.6
    assert t.battery_current == 15.5
    assert t.battery_remaining == 76


def test_home_falls_back_to_arming_position():
    s = TelemetryStore()
    s.update(msg(mavlink.MAVLink_global_position_int_message(
        0, 500_000_000, 300_000_000, 0, 0, 0, 0, 0, 0)))
    s.update(heartbeat(armed=False))
    s.update(heartbeat(armed=True))
    t = s.snapshot()
    assert (t.home_lat, t.home_lon) == (50.0, 30.0)
    assert any(e.text == "ARMED" for e in s.events())


def test_statustext_becomes_event():
    s = TelemetryStore()
    s.update(msg(mavlink.MAVLink_statustext_message(
        mavlink.MAV_SEVERITY_CRITICAL, b"PreArm: GPS not healthy")))
    ev = s.events()[-1]
    assert ev.level == "critical"
    assert "PreArm" in ev.text


def test_snapshot_is_a_copy():
    s = TelemetryStore()
    snap = s.snapshot()
    snap.mode = "HACKED"
    assert s.snapshot().mode is None


def test_messages_from_other_components_ignored():
    # e.g. a gimbal or second autopilot on the same system id must not feed the failsafes
    s = TelemetryStore(target_system=1, target_component=1)
    s.update(msg(mavlink.MAVLink_sys_status_message(
        0, 0, 0, 0, 12_000, 500, 5, 0, 0, 0, 0, 0, 0), comp=154))
    s.update(heartbeat("RTL", armed=True, comp=154))
    t = s.snapshot()
    assert t.battery_remaining is None and t.mode is None


def test_arrival_time_recorded_per_message():
    s = TelemetryStore()
    s.update(msg(mavlink.MAVLink_gps_raw_int_message(0, 3, 0, 0, 0, 0, 0, 0, 0, 10)), now=5)
    s.update(msg(mavlink.MAVLink_global_position_int_message(0, 1, 1, 0, 0, 0, 0, 0, 0)), now=7)
    t = s.snapshot()
    assert (t.last_gps, t.last_position, t.last_battery) == (5, 7, 0)
