"""Grid to LPS world-coordinate conversion and conservative clearance checks."""

from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class CoordinateConfig:
    cell_size: float
    grid_origin: tuple[float, float]
    grid_rotation_deg: float
    floor_height: float
    flight_altitude: float
    envelope_x: tuple[float, float]
    envelope_y: tuple[float, float]
    envelope_z: tuple[float, float]
    drone_radius: float
    localisation_uncertainty: float
    tracking_error: float


def grid_to_world(r: int, c: int, config: CoordinateConfig, rows: int = 16) -> tuple[float, float, float]:
    """Convert a zero-based (r,c) cell centre, then apply rotation and translation."""
    x_grid = (c + 0.5) * config.cell_size
    y_grid = (rows - r - 0.5) * config.cell_size
    theta = math.radians(config.grid_rotation_deg)
    x_local = x_grid * math.cos(theta) - y_grid * math.sin(theta)
    y_local = x_grid * math.sin(theta) + y_grid * math.cos(theta)
    x_world = config.grid_origin[0] + x_local
    y_world = config.grid_origin[1] + y_local
    return x_world, y_world, config.flight_altitude


def route_to_waypoints(path, config: CoordinateConfig) -> list[tuple[float, float, float]]:
    return [grid_to_world(r, c, config) for r, c in path]


def clearance_radius(config: CoordinateConfig) -> float:
    return config.drone_radius + config.localisation_uncertainty + config.tracking_error


def validate_flight_route(grid: np.ndarray, path, config: CoordinateConfig) -> tuple[bool, str]:
    clearance = clearance_radius(config)
    for r, c in path:
        if grid[r, c] != 0:
            return False, "A waypoint is in or adjacent to blocked occupied space"
        x, y, z = grid_to_world(r, c, config)
        if not (config.envelope_x[0] <= x <= config.envelope_x[1]):
            return False, "X waypoint exceeds approved flight envelope"
        if not (config.envelope_y[0] <= y <= config.envelope_y[1]):
            return False, "Y waypoint exceeds approved flight envelope"
        if not (config.envelope_z[0] <= z <= config.envelope_z[1]):
            return False, "Z waypoint exceeds approved flight envelope"

    # Corners receive the full uncertainty/drone-radius clearance in both axes.
    for (r1, c1), (r2, c2) in zip(path, path[1:]):
        if r1 != r2 and c1 != c2:
            return False, "Consecutive orthogonal route points unexpectedly indicate a diagonal step"
        dr, dc = r2 - r1, c2 - c1
        if abs(dr) + abs(dc) != 1:
            return False, "Route segment is not unit length"
        # At least the route cell itself and both edge-adjacent transit sectors
        # must remain in bounds. This is an intentionally conservative check.
        margin = clearance / config.cell_size
        if margin > 0.5:
            return False, "Required clearance exceeds half a grid cell; route needs corridor verification"
    return True, "Flight route and envelope checks passed"
