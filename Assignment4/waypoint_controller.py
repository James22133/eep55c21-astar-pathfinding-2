"""Hardware-independent waypoint state machine and supervisory safety checks."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from enum import Enum


class MissionState(Enum):
    PREFLIGHT = "Pre-flight"
    TAKEOFF = "Take-off"
    NAVIGATION = "Waypoint navigation"
    VERIFICATION = "Waypoint verification"
    MARKING_LOST = "Path marking lost"
    ABORT = "Abort"
    LANDING = "Landing"
    COMPLETE = "Mission complete"


@dataclass
class NavigationConfig:
    tolerance_m: float
    settle_s: float
    timeout_s: float
    surface_timeout_s: float
    speed_mps: float
    acceleration_mps2: float
    max_telemetry_age_s: float


class WaypointController:
    def __init__(self, monitor, interface, config: NavigationConfig):
        self.monitor = monitor
        self.interface = interface
        self.config = config
        self.state = MissionState.PREFLIGHT
        self.index = 0
        self.inside_since = None
        self.events = []
        self.waypoint_started = None

    def position_error(self, target):
        p = self.monitor.latest
        if p.x is None or p.y is None or p.z is None:
            return None
        return math.sqrt((target[0] - p.x)**2 + (target[1] - p.y)**2 + (target[2] - p.z)**2)

    def step(self, waypoints, surface_reading, surface_timeout_started, now=None):
        now = now or time.monotonic()
        telemetry = self.monitor.snapshot()

        if hasattr(self.interface, "link"):
            connected, reason = self.interface.link.snapshot()
            if not connected:
                self.state = MissionState.ABORT
                return "COMMUNICATION_LOSS", self.events
        if self.monitor.position_age(now) > self.config.max_telemetry_age_s:
            self.state = MissionState.ABORT
            return "STALE_TELEMETRY", self.events
        if telemetry.surface_timestamp is not None:
            surface_age = now - telemetry.surface_timestamp
            if surface_age > self.config.max_telemetry_age_s:
                self.state = MissionState.ABORT
                return "STALE_SURFACE_TELEMETRY", self.events
        if getattr(self.interface, "command_error", None):
            self.state = MissionState.ABORT
            return "COMMAND_FAILURE", self.events
        if self.index >= len(waypoints):
            self.state = MissionState.COMPLETE
            return "MISSION_COMPLETE", self.events

        target = waypoints[self.index]
        if self.waypoint_started is None:
            self.waypoint_started = now
        if now - self.waypoint_started > self.config.timeout_s:
            self.state = MissionState.ABORT
            return "WAYPOINT_TIMEOUT", self.events

        error = self.position_error(target)
        if error is None:
            self.state = MissionState.ABORT
            return "INVALID_POSITION", self.events

        if error <= self.config.tolerance_m:
            if self.inside_since is None:
                self.inside_since = now
            elif now - self.inside_since >= self.config.settle_s:
                if surface_reading not in ("LIGHT", "WHITE"):
                    self.state = MissionState.VERIFICATION
                    if surface_timeout_started is not None and now - surface_timeout_started >= self.config.surface_timeout_s:
                        self.state = MissionState.MARKING_LOST
                        return "MARKING_LOST", self.events
                    return "WAIT_FOR_MARKING", self.events
                self.events.append({"index": self.index, "target": target,
                                    "position_error": error, "surface": surface_reading})
                self.index += 1
                self.inside_since = None
                self.waypoint_started = None
                self.state = MissionState.NAVIGATION
                return "WAYPOINT_COMPLETE", self.events
        else:
            self.inside_since = None

        self.interface.go_to(*target, self.config.speed_mps)
        self.state = MissionState.NAVIGATION
        return "MOVING", self.events
