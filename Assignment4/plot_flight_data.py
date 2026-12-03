"""Plot actual recorded estimated trajectory and shutter telemetry.

This script never connects to a Crazyflie and never marks estimated data as ground truth.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mission", required=True, help="CSV or mission telemetry file")
    parser.add_argument("--planned", default="")
    parser.add_argument("--output", default="data/plots")
    args = parser.parse_args()

    rows = []
    with open(args.mission, "r", newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise SystemExit("No telemetry rows found")

    planned = []
    if args.planned:
        try:
            record = json.loads(Path(args.planned).read_text(encoding="utf-8"))
            planned = record.get("physical_waypoints", [])
        except Exception:
            planned = []

    times = [float(r["timestamp_s"]) for r in rows]
    xs = [float(r["x"]) if r.get("x") else None for r in rows]
    ys = [float(r["y"]) if r.get("y") else None for r in rows]
    shutters = [float(r["shutter"]) if r.get("shutter") else None for r in rows]

    out = Path(args.output); out.mkdir(parents=True, exist_ok=True)

    fig, ax = plt.subplots(figsize=(7, 6))
    if planned:
        ax.plot([p[0] for p in planned], [p[1] for p in planned], "b--", label="Planned waypoints")
    valid = [(x, y) for x, y in zip(xs, ys) if x is not None and y is not None]
    if valid:
        ax.plot([p[0] for p in valid], [p[1] for p in valid], "r-", label="Estimated trajectory")
    ax.set_aspect("equal"); ax.grid(alpha=0.3)
    ax.set_xlabel("LPS x (m)"); ax.set_ylabel("LPS y (m)")
    ax.set_title("Planned route and estimated trajectory - not independent ground truth")
    ax.legend(); fig.tight_layout(); fig.savefig(out / "planned_vs_estimated.png", dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(times, shutters, "-", label="Raw shutter")
    ax.set_xlabel("Time (s)"); ax.set_ylabel("motion.shutter")
    ax.set_title("Measured shutter readings")
    ax.grid(alpha=0.3); ax.legend(); fig.tight_layout()
    fig.savefig(out / "shutter_time.png", dpi=150)
    plt.close(fig)

    print("Saved offline plots from recorded telemetry to", out)


if __name__ == "__main__":
    main()
