"""Explicit pre-flight validation for supervised Crazyflie flight."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

from coordinates import CoordinateConfig


@dataclass(frozen=True)
class PreflightGate:
    approved: bool
    approved_by: str


class PreflightValidator:
    def __init__(self, config: dict):
        self.config = config

    def coordinate_config(self) -> CoordinateConfig:
        c = self.config["coordinates"]
        required = (
            "cell_size_m", "grid_origin_x_m", "grid_origin_y_m", "grid_rotation_deg",
            "floor_height_m", "flight_altitude_m", "approved_x_range_m",
            "approved_y_range_m", "approved_z_range_m", "drone_radius_m",
            "localisation_uncertainty_m", "tracking_error_m")
        missing = [name for name in required if c.get(name) is None]
        if missing:
            raise ValueError("Missing coordinate configuration: " + ", ".join(missing))
        if c["cell_size_m"] <= 0:
            raise ValueError("cell_size_m must be positive")
        if c["drone_radius_m"] <= 0:
            raise ValueError("drone_radius_m must be positive")
        for name in ("approved_x_range_m", "approved_y_range_m", "approved_z_range_m"):
            limits = c[name]
            if not isinstance(limits, list) or len(limits) != 2 or limits[0] >= limits[1]:
                raise ValueError(f"{name} must be [minimum, maximum]")
        return CoordinateConfig(
            cell_size=c["cell_size_m"], grid_origin=(c["grid_origin_x_m"], c["grid_origin_y_m"]),
            grid_rotation_deg=c["grid_rotation_deg"], floor_height=c["floor_height_m"],
            flight_altitude=c["flight_altitude_m"], envelope_x=tuple(c["approved_x_range_m"]),
            envelope_y=tuple(c["approved_y_range_m"]), envelope_z=tuple(c["approved_z_range_m"]),
            drone_radius=c["drone_radius_m"], localisation_uncertainty=c["localisation_uncertainty_m"],
            tracking_error=c["tracking_error_m"])

    def validate_config(self) -> list[str]:
        failures = []
        radio = self.config.get("radio_uri", "")
        if not radio or "SET_" in radio:
            failures.append("Assigned radio URI is not configured")
        if self.config.get("flight_mode") is not True:
            failures.append("flight_mode is not explicitly enabled")
        if self.config.get("demonstrator_approval") is not True:
            failures.append("Demonstrator approval is not recorded")
        if not self.config.get("demonstrator_name"):
            failures.append("Demonstrator name is not recorded")

        calib = self.config["calibration"]
        threshold = calib.get("classification_threshold")
        entry = calib.get("entry_dark")
        exit_dark = calib.get("exit_dark")
        dark_higher = calib.get("dark_higher")
        if threshold is None or entry is None or exit_dark is None:
            failures.append("Validated shutter thresholds are missing")
        if dark_higher not in (True, False):
            failures.append("Dark/light shutter ordering is not established")
        if not calib.get("calibration_validated"):
            failures.append("Calibration is not marked validated")
        if calib.get("accept_saturated_dark") is True:
            if calib.get("saturation_validated_at_flight_altitude") is not True:
                failures.append("Saturated-DARK classification lacks flight-altitude validation")
            if calib.get("saturation_validated_on_transition") is not True:
                failures.append("Saturated-DARK classification lacks surface-transition validation")

        nav = self.config["navigation"]
        for name in ("position_tolerance_m", "position_settle_s", "waypoint_timeout_s",
                     "surface_timeout_s", "flight_speed_mps", "acceleration_mps2",
                     "maximum_position_age_s", "minimum_battery_v", "loss_of_marking_timeout_s"):
            if nav.get(name) is None:
                failures.append(f"Navigation value missing: {name}")
        if nav.get("position_tolerance_m", 0) <= 0:
            failures.append("Position tolerance must be positive")
        if nav.get("flight_speed_mps", 0) <= 0:
            failures.append("Flight speed must be positive")

        try:
            self.coordinate_config()
        except (KeyError, ValueError, TypeError) as exc:
            failures.append(str(exc))
        return failures

    def validate_stationary_telemetry(self, monitor, duration_s: float = 3.0,
                                      known_start: tuple[float, float, float] | None = None,
                                      tolerance_m: float = 0.25) -> list[str]:
        failures = []
        samples = []
        start = time.monotonic()
        while time.monotonic() - start < duration_s:
            telemetry = monitor.snapshot()
            if telemetry.x is not None and telemetry.y is not None and telemetry.z is not None:
                samples.append((telemetry.x, telemetry.y, telemetry.z))
            time.sleep(0.05)
        if len(samples) < max(5, int(duration_s * 5)):
            failures.append("Insufficient stationary position telemetry")
        else:
            xs = [p[0] for p in samples]
            ys = [p[1] for p in samples]
            zs = [p[2] for p in samples]
            spread = max(math.sqrt((x-xs[-1])**2+(y-ys[-1])**2+(z-zs[-1])**2)
                         for x, y, z in samples)
            if spread > tolerance_m:
                failures.append(f"Stationary position estimate spread is {spread:.3f} m")
            if known_start is not None:
                mean = (sum(xs)/len(xs), sum(ys)/len(ys), sum(zs)/len(zs))
                error = math.sqrt(sum((mean[i]-known_start[i])**2 for i in range(3)))
                if error > tolerance_m:
                    failures.append(f"Stationary estimate disagrees with S by {error:.3f} m")
        return failures

    def hardware_gate(self, interface) -> bool:
        if self.validate_config():
            return False
        if not interface.cf or not interface.cf.is_connected():
            return False
        connected, reason = interface.link.snapshot()
        if not connected:
            return False
        deck = interface.deck_status()
        if not deck["flow_detected"] or not deck["loco_detected"]:
            return False
        telemetry = interface.monitor.snapshot()
        if telemetry.position_timestamp is None or interface.monitor.position_age() > self.config["navigation"]["maximum_position_age_s"]:
            return False
        if telemetry.battery_v is None:
            return False
        if telemetry.battery_v < self.config["navigation"]["minimum_battery_v"]:
            return False
        return True
