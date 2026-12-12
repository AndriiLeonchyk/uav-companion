"""Thread-safe telemetry state built from incoming MAVLink messages."""

from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, replace
from typing import Optional

from pymavlink import mavutil

MAV_TYPE_GCS = 6
MAV_TYPE_ONBOARD_CONTROLLER = 18
MAV_MODE_FLAG_SAFETY_ARMED = 128
MAV_COMP_ID_AUTOPILOT1 = 1


@dataclass
class Telemetry:
    timestamp: float = 0.0
    lat: Optional[float] = None
    lon: Optional[float] = None
    alt_rel: Optional[float] = None      # m above home
    alt_msl: Optional[float] = None      # m above mean sea level
    heading: Optional[float] = None      # deg
    groundspeed: Optional[float] = None  # m/s
    climb: Optional[float] = None        # m/s
    vn: Optional[float] = None           # m/s, ground velocity north
    ve: Optional[float] = None           # m/s, ground velocity east
    gps_fix: Optional[int] = None        # GPS_FIX_TYPE (3 = 3D)
    gps_sats: Optional[int] = None
    battery_voltage: Optional[float] = None  # V
    battery_current: Optional[float] = None  # A
    battery_remaining: Optional[int] = None  # %
    mode: Optional[str] = None
    armed: bool = False
    home_lat: Optional[float] = None
    home_lon: Optional[float] = None
    # Arrival time of the messages the failsafes depend on (0 = never received)
    last_heartbeat: float = 0.0
    last_position: float = 0.0           # GLOBAL_POSITION_INT
    last_gps: float = 0.0                # GPS_RAW_INT
    last_battery: float = 0.0            # SYS_STATUS

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class Event:
    timestamp: float
    level: str  # "info" | "warning" | "critical"
    text: str


class TelemetryStore:
    """Holds the latest vehicle state. Written by the MAVLink reader thread,
    read (as snapshots) by the safety monitor, logger and dashboard."""

    def __init__(self, target_system: int = 1,
                 target_component: int = MAV_COMP_ID_AUTOPILOT1, max_events: int = 200):
        self.target_system = target_system
        self.target_component = target_component
        self._lock = threading.Lock()
        self._t = Telemetry()
        self._events: deque[Event] = deque(maxlen=max_events)
        self._home_from_fc = False

    def snapshot(self) -> Telemetry:
        with self._lock:
            return replace(self._t)

    def add_event(self, level: str, text: str) -> None:
        with self._lock:
            self._events.append(Event(time.time(), level, text))

    def events(self) -> list[Event]:
        with self._lock:
            return list(self._events)

    def home_known(self) -> bool:
        with self._lock:
            return self._home_from_fc

    def from_autopilot(self, msg) -> bool:
        """Only the flight controller's own messages may feed the failsafes: not a
        GCS, a gimbal, another companion or a second vehicle on a shared link."""
        return (msg.get_srcSystem() == self.target_system
                and msg.get_srcComponent() == self.target_component)

    def update(self, msg, now: Optional[float] = None) -> None:
        """Apply one MAVLink message from the autopilot. Others and unknown types are ignored."""
        if not self.from_autopilot(msg):
            return
        now = time.time() if now is None else now
        mtype = msg.get_type()
        handler = getattr(self, f"_on_{mtype.lower()}", None)
        if handler is None:
            return
        with self._lock:
            handler(msg, now)
            self._t.timestamp = now

    # --- per-message handlers (called with the lock held) -----------------

    def _on_heartbeat(self, msg, now: float) -> None:
        # Ignore heartbeats from GCSs and companions sharing the autopilot's ids
        if msg.type in (MAV_TYPE_GCS, MAV_TYPE_ONBOARD_CONTROLLER):
            return
        t = self._t
        was_armed = t.armed
        t.armed = bool(msg.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
        t.mode = mavutil.mode_string_v10(msg)
        t.last_heartbeat = now
        if t.armed and not was_armed and not self._home_from_fc and t.lat is not None:
            # Fallback home (arming point) until the FC sends HOME_POSITION
            t.home_lat, t.home_lon = t.lat, t.lon
        if t.armed != was_armed:
            self._events.append(Event(now, "info", "ARMED" if t.armed else "DISARMED"))

    def _on_global_position_int(self, msg, now: float) -> None:
        t = self._t
        if msg.lat == 0 and msg.lon == 0:
            # ArduPilot sends 0,0 until it has a position estimate: not a real fix
            t.lat = t.lon = None
        else:
            t.lat = msg.lat / 1e7
            t.lon = msg.lon / 1e7
        t.alt_msl = msg.alt / 1000.0
        t.alt_rel = msg.relative_alt / 1000.0
        t.heading = None if msg.hdg == 65535 else msg.hdg / 100.0
        t.vn = msg.vx / 100.0  # cm/s -> m/s
        t.ve = msg.vy / 100.0
        t.last_position = now

    def _on_gps_raw_int(self, msg, now: float) -> None:
        self._t.gps_fix = msg.fix_type
        self._t.gps_sats = None if msg.satellites_visible == 255 else msg.satellites_visible
        self._t.last_gps = now

    def _on_sys_status(self, msg, now: float) -> None:
        t = self._t
        t.battery_voltage = None if msg.voltage_battery == 65535 else msg.voltage_battery / 1000.0
        t.battery_current = None if msg.current_battery == -1 else msg.current_battery / 100.0
        t.battery_remaining = None if msg.battery_remaining == -1 else msg.battery_remaining
        t.last_battery = now

    def _on_vfr_hud(self, msg, now: float) -> None:
        self._t.groundspeed = msg.groundspeed
        self._t.climb = msg.climb

    def _on_home_position(self, msg, now: float) -> None:
        self._t.home_lat = msg.latitude / 1e7
        self._t.home_lon = msg.longitude / 1e7
        self._home_from_fc = True

    def _on_statustext(self, msg, now: float) -> None:
        # MAV_SEVERITY: 0..2 emergency/alert/critical, 3 error, 4 warning
        level = "critical" if msg.severity <= 3 else "warning" if msg.severity == 4 else "info"
        self._events.append(Event(now, level, f"FC: {msg.text}"))
