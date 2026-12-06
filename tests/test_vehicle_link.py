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
    def __init__(self, port, refuse_arm=False, read_only_params=()):
        super().__init__(daemon=True)
        self.link = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port}", source_system=1,
                                               source_component=1)
        self.mode = COPTER_MODES["STABILIZE"]
        self.armed = False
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
