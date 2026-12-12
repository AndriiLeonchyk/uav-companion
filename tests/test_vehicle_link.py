"""Vehicle against a minimal fake ArduCopter over real UDP MAVLink.

Covers the wire-level parts (heartbeat wait, reader thread, COMMAND_ACK
matching, mode change) without needing SITL.
"""

import socket
import threading
import time

import pytest
from pymavlink import mavutil

from companion.config import Config
from companion.vehicle import CommandError, Vehicle

from .conftest import COPTER_MODES

mavlink = mavutil.mavlink


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class FakeCopter(threading.Thread):
    def __init__(self, port, refuse_arm=False, read_only_params=(), flying=False):
        super().__init__(daemon=True)
        self.link = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port}", source_system=1,
                                               source_component=1)
        # flying=True: already armed in GUIDED with a healthy GPS and battery
        self.mode = COPTER_MODES["GUIDED" if flying else "STABILIZE"]
        self.armed = flying
        self.flying = flying
        self.refuse_arm = refuse_arm
        self.params = {"SIM_GPS1_NUMSATS": 10.0}
        self.read_only_params = set(read_only_params)
        self.stop = threading.Event()

    def heartbeat(self):
        base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if self.armed:
            base |= mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        self.link.mav.heartbeat_send(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                     base, self.mode, mavlink.MAV_STATE_ACTIVE)
        if self.flying:
            self.link.mav.gps_raw_int_send(0, 3, 500_000_000, 300_000_000, 0, 0, 0, 0, 0, 12)
            self.link.mav.global_position_int_send(0, 500_000_000, 300_000_000, 0, 10_000,
                                                   0, 0, 0, 0)
            self.link.mav.sys_status_send(0, 0, 0, 0, 12_400, 500, 80, 0, 0, 0, 0, 0, 0)

    def run(self):
        last = 0
        while not self.stop.is_set():
            if time.monotonic() - last > 0.1:
                self.heartbeat()
                last = time.monotonic()
            m = self.link.recv_match(blocking=True, timeout=0.05)
            if m is None:
                continue
            t = m.get_type()
            if t == "PARAM_SET":
                if m.param_id not in self.read_only_params:
                    self.params[m.param_id] = m.param_value
                self.link.mav.param_value_send(m.param_id.encode(),
                                               self.params.get(m.param_id, 0.0),
                                               mavlink.MAV_PARAM_TYPE_REAL32, len(self.params), 0)
            elif t == "SET_MODE":
                self.mode = m.custom_mode
            elif t == "COMMAND_LONG" and m.command == mavlink.MAV_CMD_DO_SET_MODE:
                self.mode = int(m.param2)
                self.ack(m.command, mavlink.MAV_RESULT_ACCEPTED)
            elif t == "COMMAND_LONG" and m.command == mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                if self.refuse_arm:
                    self.ack(m.command, mavlink.MAV_RESULT_FAILED)
                else:
                    self.armed = m.param1 == 1
                    self.ack(m.command, mavlink.MAV_RESULT_ACCEPTED)

    def ack(self, cmd, result):
        self.link.mav.command_ack_send(cmd, result)


@pytest.fixture
def link():
    port = free_port()
    cfg = Config(connection=f"udpin:127.0.0.1:{port}")
    v = Vehicle(cfg)
    fcs = []

    def start(**kw):
        fc = FakeCopter(port, **kw)
        fc.start()
        fcs.append(fc)
        v.connect(timeout=5)
        v.wait_for(lambda t: t.mode is not None, 3, "first heartbeat parsed")
        return v, fc

    yield start
    for fc in fcs:
        fc.stop.set()
    v.close()


def test_connect_mode_and_arm(link):
    v, fc = link()
    assert v.telemetry.snapshot().mode == "STABILIZE"
    v.set_mode("GUIDED")
    assert fc.mode == COPTER_MODES["GUIDED"]
    v.arm(timeout=3)
    assert v.telemetry.snapshot().armed


def test_rejected_arm_raises(link):
    v, _ = link(refuse_arm=True)
    with pytest.raises(CommandError):
        v.arm(timeout=1)


def test_unknown_mode_raises(link):
    v, _ = link()
    with pytest.raises(CommandError, match="Unknown mode"):
        v.set_mode("WARP_DRIVE")


def test_set_param_waits_for_echo(link):
    v, fc = link()
    v.set_param("SIM_GPS1_NUMSATS", 4)
    assert fc.params["SIM_GPS1_NUMSATS"] == 4


def test_set_param_not_applied_raises(link):
    # FC answers with the old value (e.g. read-only or out of range): must not pass silently
    v, _ = link(read_only_params={"SIM_GPS1_NUMSATS"})
    with pytest.raises(CommandError, match="not set"):
        v.set_param("SIM_GPS1_NUMSATS", 4, timeout=0.6)


def test_reader_reopens_link_after_repeated_errors(monkeypatch):
    from unittest import mock
    cfg = Config(reconnect_after_errors=3)
    v = Vehicle(cfg)
    broken = mock.MagicMock()
    broken.recv_match.side_effect = OSError("device disconnected")
    fresh = mock.MagicMock()
    fresh.recv_match.return_value = None
    v.master = broken
    monkeypatch.setattr(v, "_open", lambda: fresh)
    v._start(v._reader_loop, "reader")
    try:
        deadline = time.monotonic() + 3
        while not any("reopened" in e.text for e in v.telemetry.events()):
            assert time.monotonic() < deadline, "did not reconnect"
            time.sleep(0.05)
    finally:
        v._stop.set()
    broken.close.assert_called_once()
    assert fresh.mav.command_long_send.called  # streams and home re-requested
    assert any("reconnecting" in e.text for e in v.telemetry.events())


def test_ack_from_another_component_is_ignored():
    v = Vehicle(Config())
    ack = mavlink.MAVLink_command_ack_message(mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                                              mavlink.MAV_RESULT_ACCEPTED)
    ack._header.srcSystem, ack._header.srcComponent = 1, 154  # gimbal
    v._handle(ack)
    assert v._acks == {}
    ack._header.srcComponent = 1
    v._handle(ack)
    assert v._acks == {mavlink.MAV_CMD_COMPONENT_ARM_DISARM: mavlink.MAV_RESULT_ACCEPTED}


def test_connect_skips_gcs_heartbeat():
    # MAVProxy/GCS heartbeats arrive on the same link; only the FC's ids may be used
    port = free_port()
    v = Vehicle(Config(connection=f"udpin:127.0.0.1:{port}"))
    gcs = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port}", source_system=255,
                                     source_component=190)
    stop = threading.Event()

    def beat():
        while not stop.is_set():
            gcs.mav.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            stop.wait(0.05)
    threading.Thread(target=beat, daemon=True).start()
    fc = FakeCopter(port)
    try:
        time.sleep(0.2)
        fc.start()
        v.connect(timeout=5)
        assert (v.telemetry.target_system, v.telemetry.target_component) == (1, 1)
    finally:
        stop.set()
        fc.stop.set()
        v.close()


@pytest.mark.parametrize("value, expected", [(250.0, 2.5), (2.5, 2.5), (1.2, 1.2)])
def test_wpnav_acc_read_in_either_unit(value, expected):
    # Older ArduCopter reports cm/s^2, newer m/s^2: the fence must brake at m/s^2
    v = Vehicle(Config(fence_brake_decel_mss=9.9))
    pv = mavlink.MAVLink_param_value_message(b"WPNAV_ACC", value, mavlink.MAV_PARAM_TYPE_REAL32, 1, 0)
    pv._header.srcSystem, pv._header.srcComponent = 1, 1
    v._handle(pv)
    assert v.cfg.fence_brake_decel_mss == pytest.approx(expected)
