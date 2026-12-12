"""Guided-mode missions: arm, take off, fly waypoints, land or RTL."""

from __future__ import annotations

import json
import logging
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

from .telemetry import Telemetry
from .vehicle import MissionAborted, Vehicle

log = logging.getLogger(__name__)


@dataclass
class Waypoint:
    lat: float
    lon: float
    alt: float


@dataclass
class Mission:
    takeoff_alt: float
    waypoints: list[Waypoint] = field(default_factory=list)
    end: str = "land"  # "land" | "rtl"


def load_mission(path: str | Path) -> Mission:
    """Load a mission from JSON. Missing waypoint altitude = takeoff altitude."""
    data = json.loads(Path(path).read_text())
    alt = float(data.get("takeoff_alt", 10.0))
    if alt <= 0:
        raise ValueError("takeoff_alt must be positive")
    end = data.get("end", "land").lower()
    if end not in ("land", "rtl"):
        raise ValueError(f"end must be 'land' or 'rtl', got {end!r}")
    wps = []
    for i, wp in enumerate(data.get("waypoints", [])):
        lat, lon = float(wp["lat"]), float(wp["lon"])
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ValueError(f"waypoint {i}: coordinates out of range")
        wp_alt = float(wp.get("alt", alt))
        if wp_alt <= 0:
            raise ValueError(f"waypoint {i}: alt must be positive (relative to home)")
        wps.append(Waypoint(lat, lon, wp_alt))
    return Mission(alt, wps, end)


class MissionRunner:
    def __init__(self, vehicle: Vehicle):
        self.v = vehicle

    def _guard(self, t: Telemetry) -> Optional[str]:
        # Pilot (or the FC itself) switched away from GUIDED: stop issuing commands
        if t.mode != "GUIDED":
            return f"mode changed to {t.mode}"
        if not t.armed:
            return "vehicle disarmed"
        return None

    def run(self, mission: Mission) -> bool:
        """Fly the mission. Returns True on success, False if aborted."""
        v = self.v
        ev = v.telemetry.add_event
        try:
            ev("info", f"Mission start: {len(mission.waypoints)} waypoints")
            v.wait_for(lambda t: (t.gps_fix or 0) >= 3, 120, "GPS 3D fix")
            v.set_mode("GUIDED")
            v.arm()
            v.takeoff(mission.takeoff_alt, guard=self._guard)
            for i, wp in enumerate(mission.waypoints, 1):
                ev("info", f"Waypoint {i}/{len(mission.waypoints)}")
                v.goto(wp.lat, wp.lon, wp.alt, guard=self._guard)
            if mission.end == "rtl":
                v.rtl()
                v.wait_for(lambda t: not t.armed, 300, "RTL and disarm")
            else:
                v.land()
            ev("info", "Mission complete")
            return True
        except MissionAborted as e:
            ev("warning", f"Mission aborted: {e}")
            log.warning("Mission aborted: %s", e)
            return False
