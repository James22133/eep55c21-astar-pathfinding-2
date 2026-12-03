"""Offline mission planning and validated simulated navigation sequence."""

from __future__ import annotations

import json
import time
from pathlib import Path

from planner import prescribed_map, apply_obstacle, astar, validate_route, route_cost, bfs
from coordinates import CoordinateConfig, route_to_waypoints, validate_flight_route
from surface_classifier import MedianFilter, SurfaceClassifier
from crazyflie_interface import TelemetryMonitor, CrazyflieInterface
from waypoint_controller import NavigationConfig, WaypointController


def load_config(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def plan_scenario(scenario: str):
    original = prescribed_map()
    start = (14, 1)
    goal = (14, 14)
    found, initial, reason = astar(original, start, goal)
    if not found:
        raise RuntimeError(reason)

    updated = apply_obstacle(original, scenario)
    kept = False
    valid, route_reason = validate_route(updated, initial, start, goal)
    if valid:
        route = initial
        kept = True
    else:
        found, route, reason = astar(updated, start, goal)
        if not found:
            raise RuntimeError("No replacement route exists")
        valid, route_reason = validate_route(updated, route, start, goal)
        if not valid:
            raise RuntimeError(route_reason)

    reference_found, reference = bfs(updated, start, goal)
    if not reference_found or route_cost(route) != route_cost(reference):
        raise RuntimeError("A* route failed independent BFS optimality check")
    return original, updated, initial, route, kept


def build_coordinate_config(raw: dict) -> CoordinateConfig:
    c = raw["coordinates"]
    if any(c[key] is None for key in (
        "cell_size_m", "grid_origin_x_m", "grid_origin_y_m", "grid_rotation_deg",
        "floor_height_m", "flight_altitude_m", "approved_x_range_m", "approved_y_range_m",
        "approved_z_range_m", "drone_radius_m", "localisation_uncertainty_m", "tracking_error_m")
    ):
        raise RuntimeError("Physical coordinate and clearance fields must be configured")
    n = raw["navigation"]
    return CoordinateConfig(
        cell_size=c["cell_size_m"], grid_origin=(c["grid_origin_x_m"], c["grid_origin_y_m"]),
        grid_rotation_deg=c["grid_rotation_deg"], floor_height=c["floor_height_m"],
        flight_altitude=c["flight_altitude_m"], envelope_x=tuple(c["approved_x_range_m"]),
        envelope_y=tuple(c["approved_y_range_m"]), envelope_z=tuple(c["approved_z_range_m"]),
        drone_radius=c["drone_radius_m"], localisation_uncertainty=c["localisation_uncertainty_m"],
        tracking_error=c["tracking_error_m"])


def dry_run(config_path: str = "config.example.json"):
    config = load_config(config_path)
    if config.get("flight_mode", False):
        raise RuntimeError("Dry-run refused because flight_mode is true")
    for scenario in ("ORIGINAL", "B2", "B3"):
        original, updated, initial, route, kept = plan_scenario(scenario)
        print(f"{scenario}: cost={route_cost(route)} moves, retained={kept}")

    try:
        coord = build_coordinate_config(config)
    except RuntimeError as exc:
        print(f"Physical conversion: NOT CONFIGURED ({exc})")
        return

    _, updated, _, route, _ = plan_scenario(config["scenario"])
    ok, reason = validate_flight_route(updated, route, coord)
    print("Physical route:", reason if ok else "REJECTED: " + reason)


def run_simulation(config_path: str = "config.example.json"):
    config = load_config(config_path)
    _, updated, _, route, kept = plan_scenario(config["scenario"])
    try:
        coord = build_coordinate_config(config)
    except RuntimeError:
        print("Simulation requires only the selected grid route; physical values are unconfigured")
        waypoints = [(float(r), float(c), 0.5) for r, c in route]
    else:
        waypoints = route_to_waypoints(route, coord)

    nav = config["navigation"]
    monitor = TelemetryMonitor()
    monitor.update(x=waypoints[0][0], y=waypoints[0][1], z=waypoints[0][2])
    controller = WaypointController(monitor, CrazyflieInterface(config["radio_uri"]), NavigationConfig(
        tolerance_m=nav["position_tolerance_m"], settle_s=nav["position_settle_s"],
        timeout_s=nav["waypoint_timeout_s"], surface_timeout_s=nav["surface_timeout_s"],
        speed_mps=nav["flight_speed_mps"], acceleration_mps2=nav["acceleration_mps2"],
        max_telemetry_age_s=nav["maximum_position_age_s"]))

    calib = config["calibration"]
    if calib["classification_threshold"] is None:
        print("Simulated surface verification unavailable: calibration threshold is not configured")
        surface_reading = "UNKNOWN"
    else:
        surface_reading = "LIGHT"

    print(f"Scenario={config['scenario']} kept={kept} waypoints={len(waypoints)}")
    print("SIMULATION ONLY: no Crazyflie connection or motor command")


if __name__ == "__main__":
    dry_run()
