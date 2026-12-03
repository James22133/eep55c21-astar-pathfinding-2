"""Assignment 4 entry point. Default mode is offline and never flies."""

import argparse


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.example.json")
    parser.add_argument("--mode", choices=("dry-run", "simulate", "flight"), default="dry-run")
    args = parser.parse_args()

    if args.mode == "dry-run":
        from mission import dry_run
        dry_run(args.config)
    elif args.mode == "simulate":
        from mission import run_simulation
        run_simulation(args.config)
    else:
        import json
        import time
        from mission import plan_scenario
        from coordinates import route_to_waypoints, validate_flight_route
        from crazyflie_interface import HardwareCrazyflieInterface, TelemetryMonitor
        from preflight import PreflightValidator
        from mission_supervisor import MissionSupervisor

        with open(args.config, "r", encoding="utf-8") as handle:
            config = json.load(handle)
        validator = PreflightValidator(config)
        failures = validator.validate_config()
        if not config.get("emergency_procedure_verified"):
            failures.append("Emergency procedure is not verified")
        if failures:
            raise SystemExit("Flight refused by pre-flight validation:\n- " + "\n- ".join(failures))

        _, grid, _, route, _ = plan_scenario(config["scenario"])
        coordinate = validator.coordinate_config()
        ok, reason = validate_flight_route(grid, route, coordinate)
        if not ok:
            raise SystemExit("Flight refused: " + reason)
        waypoints = route_to_waypoints(route, coordinate)
        monitor = TelemetryMonitor()

        def hardware_gates(interface):
            return validator.hardware_gate(interface)

        interface = HardwareCrazyflieInterface(config["radio_uri"], monitor, hardware_gates)
        try:
            interface.connect()
            supervisor = MissionSupervisor(config, interface, monitor, validator, waypoints)
            ok, failures = supervisor.preflight()
            if not ok:
                raise RuntimeError("Pre-flight hardware validation failed: " + "; ".join(failures))
            start_xy = tuple(waypoints[0][:2])
            known_start = (waypoints[0][0], waypoints[0][1], coordinate.floor_height_m)
            stationary_failures = validator.validate_stationary_telemetry(
                monitor, duration_s=3.0, known_start=known_start,
                tolerance_m=max(0.25, config["navigation"]["position_tolerance_m"]))
            if stationary_failures:
                raise RuntimeError("Stationary localisation validation failed: " + "; ".join(stationary_failures))

            interface.take_off(coordinate.flight_altitude,
                               config["navigation"]["flight_speed_mps"],
                               start_xy=start_xy,
                               landing_height=coordinate.floor_height_m)
            while True:
                result = supervisor.step_once()
                terminal = ("MISSION_COMPLETE", "LOW_BATTERY", "UNRELIABLE_SURFACE",
                            "COMMUNICATION_LOSS", "STALE_TELEMETRY", "STALE_SURFACE_TELEMETRY",
                            "INVALID_POSITION", "WAYPOINT_TIMEOUT", "MARKING_LOST", "COMMAND_FAILURE")
                if result in terminal:
                    break
                time.sleep(0.1)
            supervisor.save_telemetry("data")
            print("Flight mission terminated:", supervisor.termination_reason or result)
        except Exception as exc:
            raise SystemExit("Supervised flight aborted: " + str(exc))
        finally:
            interface.close()


if __name__ == "__main__":
    main()
