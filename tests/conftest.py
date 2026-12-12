import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from companion.config import Config
from companion.telemetry import Telemetry

COPTER_MODES = {"STABILIZE": 0, "GUIDED": 4, "RTL": 6, "LAND": 9}


def msg(m, src=1, comp=1):
    """Give a hand-built MAVLink message a source system and component id."""
    m._header.srcSystem = src
    m._header.srcComponent = comp
    return m


def heartbeat(mode="GUIDED", armed=False, src=1, mav_type=mavlink.MAV_TYPE_QUADROTOR, comp=1):
    base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
    if armed:
        base |= mavlink.MAV_MODE_FLAG_SAFETY_ARMED
    return msg(mavlink.MAVLink_heartbeat_message(
        mav_type, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, base,
        COPTER_MODES[mode], mavlink.MAV_STATE_ACTIVE, 3), src, comp)


def flying(**kw) -> Telemetry:
    """Healthy, armed vehicle hovering at home; override fields with kw."""
    t = Telemetry(armed=True, mode="GUIDED", lat=50.0, lon=30.0, alt_rel=10.0,
                  home_lat=50.0, home_lon=30.0, gps_fix=3, gps_sats=12,
                  battery_remaining=80, battery_voltage=12.4)
    for k, v in kw.items():
        setattr(t, k, v)
    return t


@pytest.fixture
def cfg():
    return Config(failsafe_debounce_s=2.0)
