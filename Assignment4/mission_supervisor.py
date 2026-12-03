"""Bounded supervised-flight mission supervisor.

This module contains real flight orchestration but cannot be used by offline main modes.
"""

from __future__ import annotations

import csv
import time
from pathlib import Path

from waypoint_controller import MissionState, NavigationConfig, WaypointController
from surface_classifier import MedianFilter, SurfaceClassifier


class MissionSupervisor:
    def __init__(self, config: dict, interface, monitor, validator, waypoints,
                 start_time: float | None = None):
        self.config = config
        self.interface = interface
        self.monitor = monitor
        self.validator = validator
        self.waypoints = waypoints
        nav = config["navigation"]
        self.controller = WaypointController(
            monitor, interface,
            NavigationConfig(nav["position_tolerance_m"], nav["position_settle_s"],
                             nav["waypoint_timeout_s"], nav["surface_timeout_s"],
                             nav["flight_speed_mps"], nav["acceleration_mps2"],
                             nav["maximum_position_age_s"]))
        calib = config["calibration"]
        self.filter = MedianFilter(5)
        self.classifier = SurfaceClassifier(
            calib["dark_higher"], calib["entry_dark"], calib["exit_dark"],
            calib["minimum_squal"], calib.get("saturated_limit", 8191),
            calib.get("accept_saturated_dark", False))
        self.surface_timeout_started = None
        self.last_surface = "UNKNOWN"
        self.termination_reason = None
        self.telemetry_rows = []
        self.start_time = start_time or time.monotonic()

    def preflight(self) -> tuple[bool, list[str]]:
        failures = self.validator.validate_config()
        if not self.config.get("emergency_procedure_verified"):
            failures.append("Emergency procedure is not verified")
        if failures:
            return False, failures
        if not self.interface.link.snapshot()[0]:
            return False, ["Radio link is not connected"]
        deck = self.interface.deck_status()
        if not deck["flow_detected"]:
            return False, ["Flow Deck V2 was not detected"]
        if not deck["loco_detected"]:
            return False, ["Loco Positioning Deck was not detected"]
        return True, []

    def abort(self, reason: str):
        if self.termination_reason is not None:
            return
        self.termination_reason = reason
        self.controller.state = MissionState.ABORT
        self.interface.request_abort()
        if hasattr(self.interface, "link"):
            connected, _ = self.interface.link.snapshot()
            if connected:
                try:
                    landed = self.interface.land(
                        self.config["navigation"]["flight_speed_mps"],
                        self.config["coordinates"]["floor_height_m"])
                    if landed:
                        self.controller.state = MissionState.LANDING
                        self.termination_reason = reason + "; controlled landing command transmitted"
                    else:
                        self.controller.state = MissionState.LANDING
                        self.termination_reason = reason + "; controlled landing could not be confirmed"
                except Exception:
                    self.termination_reason = reason + "; controlled landing transmission failed"
        else:
            self.termination_reason = reason

    def record_telemetry(self):
        t = self.monitor.snapshot()
        self.telemetry_rows.append({
            "timestamp_s": time.monotonic() - self.start_time,
            "x": t.x, "y": t.y, "z": t.z, "vx": t.vx, "vy": t.vy, "vz": t.vz,
            "battery_v": t.battery_v, "shutter": t.shutter, "squal": t.squal,
            "surface_valid": getattr(self.classifier, "last_valid", None),
            "surface_saturated": getattr(self.classifier, "last_saturated", None),
            "surface_classification": getattr(self, "last_surface", "UNKNOWN"),
            "state": self.controller.state.value,
        })

    def save_telemetry(self, directory: str):
        if not self.telemetry_rows:
            return
        path = Path(directory)
        path.mkdir(parents=True, exist_ok=True)
        output = path / "telemetry.csv"
        with open(output, "w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(self.telemetry_rows[0]))
            writer.writeheader(); writer.writerows(self.telemetry_rows)

    def step_once(self, now: float | None = None):
        if self.termination_reason is not None:
            return self.termination_reason
        now = now or time.monotonic()
        telemetry = self.monitor.snapshot()

        if telemetry.battery_v is not None:
            if telemetry.battery_v < self.config["navigation"]["minimum_battery_v"]:
                self.abort("LOW_BATTERY")
                return "LOW_BATTERY"

        shutter = telemetry.shutter
        squal = telemetry.squal
        filtered = None
        surface = "UNKNOWN"
        if shutter is not None:
            filtered = self.filter.update(shutter)
        if filtered is not None:
            surface = self.classifier.update(filtered, squal)
        self.last_surface = surface

        if surface == "UNKNOWN":
            if self.surface_timeout_started is None:
                self.surface_timeout_started = now
            if now - self.surface_timeout_started >= self.config["navigation"]["loss_of_marking_timeout_s"]:
                self.abort("UNRELIABLE_SURFACE")
                return "UNRELIABLE_SURFACE"
        elif surface == "LIGHT" or surface == "WHITE":
            self.surface_timeout_started = None
        else:
            if self.surface_timeout_started is None:
                self.surface_timeout_started = now

        result, events = self.controller.step(
            self.waypoints, surface, self.surface_timeout_started, now)
        self.record_telemetry()

        if result in ("COMMUNICATION_LOSS", "STALE_TELEMETRY", "STALE_SURFACE_TELEMETRY",
                      "INVALID_POSITION", "WAYPOINT_TIMEOUT", "MARKING_LOST",
                      "COMMAND_FAILURE"):
            self.abort(result)
        return result
