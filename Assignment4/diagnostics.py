"""Non-flying Crazyflie connection and telemetry diagnostics."""

from __future__ import annotations

import argparse
import time


def main():
    parser = argparse.ArgumentParser(description="Non-flying Crazyflie diagnostics")
    parser.add_argument("--uri", default="radio://0/80/2M/SET_ASSIGNED_ADDRESS")
    parser.add_argument("--duration", type=float, default=10.0)
    args = parser.parse_args()
    if "SET_ASSIGNED_ADDRESS" in args.uri:
        raise SystemExit("Refusing to connect: configure the assigned radio URI")

    try:
        import cflib.crtp
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.log import LogConfig
        from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
        from cflib.crazyflie.syncLogger import SyncLogger
    except ImportError as exc:
        raise SystemExit("cflib is not installed: pip install -r requirements.txt") from exc

    cflib.crtp.init_drivers()
    config = LogConfig(name="A4Diagnostics", period_in_ms=100)
    variables = (
        ("stateEstimate.x", "float"), ("stateEstimate.y", "float"),
        ("stateEstimate.z", "float"), ("stateEstimate.vx", "float"),
        ("stateEstimate.vy", "float"), ("stateEstimate.vz", "float"),
        ("pm.vbat", "float"), ("motion.shutter", "uint16_t"),
        ("motion.squal", "uint8_t"))
    for name, dtype in variables:
        try:
            config.add_variable(name, dtype)
        except Exception as exc:
            print(f"Skipping unavailable logging variable {name}: {exc}")

    print("Close Crazyflie Client before running. No flight commands are issued.")
    try:
        with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./data/cache")) as scf:
            start = time.monotonic()
            with SyncLogger(scf, config) as logger:
                for _, data, _ in logger:
                    elapsed = time.monotonic() - start
                    if elapsed >= args.duration:
                        break
                    print(" ".join(f"{k}={v}" for k, v in data.items()))
    except Exception as exc:
        if "packet" in str(exc).lower() or "lost" in str(exc).lower():
            raise SystemExit(f"Radio link lost or unreliable: {exc}")
        raise SystemExit(f"Connection failed: {exc}")


if __name__ == "__main__":
    main()
