"""Non-flying Crazyflie Flow Deck shutter and squal calibration recorder."""

from __future__ import annotations

import argparse
import csv
import time
from collections import deque
from datetime import datetime
from statistics import median
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description="Record non-flying Flow Deck telemetry")
    parser.add_argument("--uri", default="radio://0/80/2M/SET_RADIO_ADDRESS")
    parser.add_argument("--surface", choices=("light", "dark", "validation"), required=True)
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--output", default="data")
    args = parser.parse_args()

    if "SET_RADIO_ADDRESS" in args.uri:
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
    config = LogConfig(name="SurfaceCalibration", period_in_ms=100)
    config.add_variable("motion.shutter", "uint16_t")
    config.add_variable("motion.squal", "uint8_t")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = Path(args.output)
    out_dir.mkdir(parents=True, exist_ok=True)
    output = out_dir / f"shutter_{args.surface}_{stamp}.csv"
    recent = deque(maxlen=5)

    try:
        with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache=str(out_dir / "cache"))) as scf:
            with open(output, "w", newline="", encoding="utf-8") as handle:
                writer = csv.writer(handle)
                writer.writerow(["time_s", "shutter", "median_shutter", "squal", "surface"])
                start = time.monotonic()
                with SyncLogger(scf, config) as logger:
                    for _, data, _ in logger:
                        elapsed = time.monotonic() - start
                        if elapsed >= args.duration:
                            break
                        shutter = int(data["motion.shutter"])
                        squal = int(data["motion.squal"])
                        recent.append(shutter)
                        filtered = median(recent)
                        writer.writerow([elapsed, shutter, filtered, squal, args.surface])
                        print(f"{elapsed:6.2f} s  shutter={shutter:5d}  median={filtered:6.1f}  squal={squal:3d}")
    except Exception as exc:
        raise SystemExit(f"Calibration connection failed: {exc}")

    print(f"Saved {output}. No motors were armed.")


if __name__ == "__main__":
    main()
