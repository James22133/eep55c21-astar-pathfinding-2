"""Timestamped CSV and JSON mission evidence helpers."""

from __future__ import annotations

import csv
import json
from datetime import datetime
from pathlib import Path


def create_mission_log(directory: str, scenario: str, grid_path, waypoints, metadata: dict) -> tuple[dict, Path]:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out = Path(directory) / f"mission_{scenario.lower()}_{stamp}"
    out.mkdir(parents=True, exist_ok=True)
    record = {"scenario": scenario, "grid_path": [list(p) for p in grid_path],
              "physical_waypoints": [list(p) for p in waypoints], "metadata": metadata,
              "trajectory_estimate": [], "surface_samples": [], "position_errors": [],
              "waypoint_events": [], "termination_reason": None}
    (out / "mission.json").write_text(json.dumps(record, indent=2), encoding="utf-8")
    return record, out


def append_telemetry_csv(directory: Path, rows: list[dict]):
    if not rows:
        return
    path = directory / "telemetry.csv"
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)
