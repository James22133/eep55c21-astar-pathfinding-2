"""Offline validation of laboratory configuration and selected route."""

from __future__ import annotations

import argparse

from mission import plan_scenario
from coordinates import validate_flight_route
from preflight import PreflightValidator


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.example.json")
    args = parser.parse_args()

    import json
    with open(args.config, "r", encoding="utf-8") as handle:
        config = json.load(handle)

    validator = PreflightValidator(config)
    failures = validator.validate_config()
    if not config.get("emergency_procedure_verified"):
        failures.append("Emergency procedure is not verified")

    if failures:
        print("Pre-flight configuration is incomplete:")
        for failure in failures:
            print("- " + failure)
        raise SystemExit(1)

    _, grid, _, route, kept = plan_scenario(config["scenario"])
    coordinate = validator.coordinate_config()
    route_ok, route_reason = validate_flight_route(grid, route, coordinate)
    if not route_ok:
        print("Pre-flight configuration is unsafe:")
        print("- " + route_reason)
        raise SystemExit(1)

    print(f"Static validation passed: {config['scenario']}")
    print(f"Route cost: {len(route) - 1} moves")
    print(f"Initial route retained: {kept}")
    print("This check does not connect to a drone or issue flight commands.")


if __name__ == "__main__":
    main()
