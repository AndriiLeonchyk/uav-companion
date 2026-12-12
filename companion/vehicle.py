"""MAVLink link to the flight controller and high-level vehicle commands.

One background thread owns all reads from the link (so commands never race
each other on recv); commands send and then wait for the telemetry store or
COMMAND_ACK to reflect the result.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable, Optional

from pymavlink import mavutil

from .config import Config
from .geo import distance_m
from .telemetry import Telemetry, TelemetryStore

log = logging.getLogger(__name__)

mavlink = mavutil.mavlink


class CommandError(RuntimeError):
    pass


class MissionAborted(RuntimeError):
    """Raised by waits when a failsafe fired or the pilot took over."""


# Messages the failsafes need (id -> MAVLink name); rates are set per message
# because SRx_ stream parameters on a real serial port may be 0 (= no telemetry)
STREAMED = {
    mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: "GLOBAL_POSITION_INT",
    mavlink.MAVLINK_MSG_ID_GPS_RAW_INT: "GPS_RAW_INT",
    mavlink.MAVLINK_MSG_ID_SYS_STATUS: "SYS_STATUS",
    mavlink.MAVLINK_MSG_ID_VFR_HUD: "VFR_HUD",
}


class Vehicle:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.master: Optional[mavutil.mavfile] = None
        self.telemetry = TelemetryStore()
        # Set by the safety monitor; aborts any running mission
        self.failsafe = threading.Event()
        self._stop = threading.Event()
        self._send_lock = threading.Lock()
        self._ack_cond = threading.Condition()
        self._acks: dict[int, int] = {}
        self._params: dict[str, float] = {}
        self._threads: list[threading.Thread] = []

    # --- connection ---------------------------------------------------------

    def connect(self, timeout: float = 30.0) -> None:
        log.info("Connecting to %s", self.cfg.connection)
        self.master = self._open()
        # The first heartbeat may be MAVProxy's or a GCS's: wait for the autopilot's
        deadline = time.monotonic() + timeout
        while True:
            left = deadline - time.monotonic()
            hb = self.master.wait_heartbeat(timeout=max(left, 0.01)) if left > 0 else None
            if hb is None:
                raise TimeoutError(f"No autopilot heartbeat from {self.cfg.connection} in {timeout}s")
            if hb.type not in (mavlink.MAV_TYPE_GCS, mavlink.MAV_TYPE_ONBOARD_CONTROLLER):
                break
        self.master.target_system = hb.get_srcSystem()
        self.master.target_component = hb.get_srcComponent()
        # From now on only this system/component counts as "the flight controller"
        self.telemetry.target_system = hb.get_srcSystem()
        self.telemetry.target_component = hb.get_srcComponent()
        log.info("Heartbeat from system %d component %d",
                 hb.get_srcSystem(), hb.get_srcComponent())
        self._request_streams()
        self._start(self._reader_loop, "mavlink-reader")
        self._start(self._heartbeat_loop, "companion-heartbeat")
        self.telemetry.add_event("info", f"Connected to {self.cfg.connection}")

    def _open(self) -> mavutil.mavfile:
        return mavutil.mavlink_connection(
            self.cfg.connection,
            source_system=self.cfg.source_system,
            source_component=self.cfg.source_component,
        )

    def _request_streams(self) -> None:
        m, ts, tc = self.master, self.telemetry.target_system, self.telemetry.target_component
        with self._send_lock:
            # Old-style request (SITL, older firmware) ...
            m.mav.request_data_stream_send(ts, tc, mavlink.MAV_DATA_STREAM_ALL,
                                           self.cfg.stream_rate_hz, 1)
            # ... and per-message intervals, which override SRx_ = 0 on newer ArduPilot
            interval_us = 1e6 / self.cfg.stream_rate_hz
            for msg_id in STREAMED:
                m.mav.command_long_send(ts, tc, mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                        msg_id, interval_us, 0, 0, 0, 0, 0)
            # Braking deceleration for the predictive fence
            m.mav.param_request_read_send(ts, tc, b"WPNAV_ACC", -1)
        self._request_home()

    def _request_home(self) -> None:
        # The fallback home (arming point) does not exist after a restart in
        # flight, so ask the FC explicitly instead of waiting for it to send one
        m = self.master
        m.mav.command_long_send(self.telemetry.target_system, self.telemetry.target_component,
                                mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                                mavlink.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)

    def close(self) -> None:
        self._stop.set()
        for t in self._threads:
            t.join(timeout=2)
        if self.master is not None:
            self.master.close()

    @property
    def threads(self) -> list[threading.Thread]:
        """The link's reader and heartbeat threads (for supervision)."""
        return list(self._threads)

    def _start(self, target: Callable[[], None], name: str) -> None:
        t = threading.Thread(target=target, name=name, daemon=True)
        t.start()
        self._threads.append(t)

    def _reader_loop(self) -> None:
        errors = 0
        while not self._stop.is_set():
            try:
                msg = self.master.recv_match(blocking=True, timeout=1.0)
                errors = 0
            except Exception as e:  # link hiccup, or the port is gone
                errors += 1
                if errors == 1:
                    log.exception("MAVLink read error")
                if errors >= self.cfg.reconnect_after_errors:
                    self._reconnect(e)
                    errors = 0
                else:
                    time.sleep(0.5)
                continue
            if msg is None or msg.get_type() == "BAD_DATA":
                continue
            self._handle(msg)

    def _handle(self, msg) -> None:
        if not self.telemetry.from_autopilot(msg):
            return
        mtype = msg.get_type()
        if mtype == "COMMAND_ACK":
            # Only ACKs addressed to us (0 = old firmware without the fields)
            ts = getattr(msg, "target_system", 0)
            tc = getattr(msg, "target_component", 0)
            if ts in (0, self.cfg.source_system) and tc in (0, self.cfg.source_component):
                with self._ack_cond:
                    self._acks[msg.command] = msg.result
                    self._ack_cond.notify_all()
        elif mtype == "PARAM_VALUE":
            with self._ack_cond:
                self._params[msg.param_id] = msg.param_value
                self._ack_cond.notify_all()
            if msg.param_id == "WPNAV_ACC" and msg.param_value > 0:
                # cm/s^2 up to ArduCopter 4.6 (range 50..500), m/s^2 since (0.5..5)
                v = msg.param_value
                decel = v / 100.0 if v > 20 else v
                if decel != self.cfg.fence_brake_decel_mss:
                    log.info("Fence braking deceleration from WPNAV_ACC: %.2f m/s^2", decel)
                    self.cfg.fence_brake_decel_mss = decel
        self.telemetry.update(msg)

    def _reconnect(self, error: Exception) -> None:
        """Reopen the port (a replugged USB/UART adapter comes back as a new device)."""
        log.error("Link failing (%s); reopening %s", error, self.cfg.connection)
        self.telemetry.add_event("critical", f"MAVLink link error, reconnecting: {error}")
        delay = 1.0
        while not self._stop.is_set():
            try:
                new = self._open()
            except Exception as e:
                log.warning("Reconnect failed (%s); retrying in %.0f s", e, delay)
                self._stop.wait(delay)
                delay = min(delay * 2, 10.0)
                continue
            # set_mode() addresses the FC through these
            new.target_system = self.telemetry.target_system
            new.target_component = self.telemetry.target_component
            with self._send_lock:
                old, self.master = self.master, new
            try:
                old.close()
            except Exception:
                pass
            self._request_streams()
            self.telemetry.add_event("warning", "MAVLink link reopened")
            return

    def _heartbeat_loop(self) -> None:
        n = 0
        while not self._stop.wait(1.0):
            n += 1
            try:
                with self._send_lock:
                    self.master.mav.heartbeat_send(
                        mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                        mavlink.MAV_AUTOPILOT_INVALID, 0, 0, mavlink.MAV_STATE_ACTIVE,
                    )
                    if n % 5 == 0 and not self.telemetry.home_known():
                        self._request_home()
            except Exception:  # keep beating: the next send may work again
                log.exception("Heartbeat send failed")

    # --- low-level commands ---------------------------------------------------

    def command_long(self, command: int, *params: float,
                     wait_ack: bool = True, timeout: float = 3.0) -> Optional[int]:
        p = list(params) + [0.0] * (7 - len(params))
        with self._ack_cond:
            self._acks.pop(command, None)
        with self._send_lock:
            self.master.mav.command_long_send(
                self.telemetry.target_system, self.telemetry.target_component,
                command, 0, *p,
            )
        if not wait_ack:
            return None
        with self._ack_cond:
            ok = self._ack_cond.wait_for(lambda: command in self._acks, timeout=timeout)
            if not ok:
                raise CommandError(f"No ACK for command {command}")
            result = self._acks.pop(command)
        if result != mavlink.MAV_RESULT_ACCEPTED:
            raise CommandError(f"Command {command} rejected (result={result})")
        return result

    def set_param(self, name: str, value: float, timeout: float = 3.0,
                  retries: int = 3) -> None:
        """Set a flight-controller parameter and wait until it echoes the new value."""
        value = float(value)

        def confirmed() -> bool:
            got = self._params.get(name)
            return got is not None and abs(got - value) <= 1e-4 * max(1.0, abs(value))

        for _ in range(retries):
            with self._ack_cond:
                self._params.pop(name, None)
            with self._send_lock:
                self.master.mav.param_set_send(
                    self.telemetry.target_system, self.telemetry.target_component,
                    name.encode(), value, mavlink.MAV_PARAM_TYPE_REAL32,
                )
            with self._ack_cond:
                if self._ack_cond.wait_for(confirmed, timeout=timeout / retries):
                    log.info("Param %s = %g", name, value)
                    return
        got = self._params.get(name)
        raise CommandError(f"Param {name} not set to {value} (last reply: {got})")

    def wait_for(self, predicate: Callable[[Telemetry], bool], timeout: float,
                 what: str, guard: Optional[Callable[[Telemetry], Optional[str]]] = None,
                 poll: float = 0.2) -> Telemetry:
        """Block until predicate(telemetry) is true.

        guard(telemetry) may return a reason string to abort (MissionAborted).
        A triggered failsafe always aborts when a guard is given.
        """
        deadline = time.monotonic() + timeout
        while True:
            t = self.telemetry.snapshot()
            if predicate(t):
                return t
            if guard is not None:
                if self.failsafe.is_set():
                    raise MissionAborted("failsafe triggered")
                reason = guard(t)
                if reason:
                    raise MissionAborted(reason)
            if time.monotonic() > deadline:
                raise TimeoutError(f"Timed out waiting for {what}")
            time.sleep(poll)

    # --- high-level commands --------------------------------------------------

    def set_mode(self, mode: str, timeout: float = 5.0) -> None:
        mapping = self.master.mode_mapping() or {}
        if mode not in mapping:
            raise CommandError(f"Unknown mode {mode!r}; available: {sorted(mapping)}")
        with self._send_lock:
            self.master.set_mode(mapping[mode])
        self.wait_for(lambda t: t.mode == mode, timeout, f"mode {mode}")
        log.info("Mode -> %s", mode)

    def arm(self, timeout: float = 60.0) -> None:
        """Arm, retrying while pre-arm checks (EKF, GPS) are still settling."""
        deadline = time.monotonic() + timeout
        while True:
            try:
                self.command_long(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                self.wait_for(lambda t: t.armed, 5.0, "armed")
                log.info("Armed")
                return
            except (CommandError, TimeoutError) as e:
                if time.monotonic() > deadline:
                    raise CommandError(f"Could not arm: {e}") from e
                log.info("Arming not ready yet (%s), retrying", e)
                time.sleep(2.0)

    def takeoff(self, alt: float, guard=None, timeout: float = 60.0) -> None:
        self.command_long(mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)
        self.wait_for(lambda t: (t.alt_rel or 0) >= alt * 0.95, timeout,
                      f"takeoff to {alt} m", guard)
        log.info("Reached %.1f m", alt)

    def goto(self, lat: float, lon: float, alt: float, guard=None,
             timeout: Optional[float] = None) -> None:
        # Position-only setpoint: ignore velocity, acceleration and yaw fields
        type_mask = 0b0000_1111_1111_1000
        with self._send_lock:
            self.master.mav.set_position_target_global_int_send(
                0, self.telemetry.target_system, self.telemetry.target_component,
                mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, type_mask,
                int(lat * 1e7), int(lon * 1e7), alt,
                0, 0, 0, 0, 0, 0, 0, 0,
            )
        r = self.cfg.waypoint_radius_m

        def reached(t: Telemetry) -> bool:
            return (t.lat is not None and distance_m(t.lat, t.lon, lat, lon) <= r
                    and t.alt_rel is not None and abs(t.alt_rel - alt) <= max(r, 1.0))

        self.wait_for(reached, timeout or self.cfg.waypoint_timeout_s,
                      f"waypoint {lat:.6f},{lon:.6f}", guard)

    def land(self, wait: bool = True, timeout: float = 120.0) -> None:
        self.set_mode("LAND")
        if wait:
            self.wait_for(lambda t: not t.armed, timeout, "landing and disarm")

    def rtl(self) -> None:
        self.set_mode("RTL")
