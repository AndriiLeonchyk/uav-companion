"""Runtime configuration. Defaults are tuned for ArduPilot SITL."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class Config:
    # MAVLink link, e.g. "udp:127.0.0.1:14550" (SITL) or "/dev/serial0,921600" (Pi UART)
    connection: str = "udp:127.0.0.1:14550"
    # Companion computers conventionally use MAV_COMP_ID_ONBOARD_COMPUTER (191)
    source_system: int = 1
    source_component: int = 191
    stream_rate_hz: int = 4
    # No HEARTBEAT (or no position/GPS/battery message, once seen) for this long
    # while armed = link lost / data stale: a failsafe, not "last values are fine"
    link_timeout_s: float = 3.0
    # Consecutive read errors (e.g. USB/UART unplugged) before reopening the port
    reconnect_after_errors: int = 5

    # Failsafe thresholds
    battery_rtl_percent: int = 25         # RTL at or below this remaining %
    battery_rtl_voltage: float = 0.0      # RTL below this voltage; 0 disables
    # Below this fix type the companion LANDs instead of RTL (no position to fly home on)
    gps_min_fix: int = 3                  # 3 = 3D fix
    gps_min_sats: int = 6
    failsafe_debounce_s: float = 3.0      # condition must hold this long before acting
    # Position is not noisy like battery voltage, and every second of delay is
    # distance flown outside the fence (SITL test: 3 s at 10 m/s = 55 m overshoot)
    fence_debounce_s: float = 1.0
    # Predictive fence: act when the point where the copter would *stop* is outside.
    # Braking at WPNAV_ACC (ArduCopter default 2.5 m/s^2; read from the FC at
    # connect when it answers) after a reaction delay
    # (debounce + check period + mode switch); the copter may still be accelerating
    # during that delay, so the measured outward acceleration is taken into account.
    fence_brake_decel_mss: float = 2.5
    fence_reaction_s: float = 1.5

    # Geofence (relative to home); 0 disables each limit
    fence_radius_m: float = 0.0
    fence_max_alt_m: float = 0.0

    # Missions
    takeoff_alt_m: float = 10.0
    waypoint_radius_m: float = 2.0
    waypoint_timeout_s: float = 120.0

    # Logging
    log_dir: str = "logs"
    log_rate_hz: float = 2.0
    log_keep: int = 50                    # flight logs kept; oldest deleted; 0 keeps all

    # Web dashboard (read-only, no auth): localhost unless explicitly exposed
    dashboard_host: str = "127.0.0.1"
    dashboard_port: int = 8080
