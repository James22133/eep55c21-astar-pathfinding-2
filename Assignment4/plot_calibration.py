"""Generate figures from the 20 November 2026 real calibration recordings."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import matplotlib.pyplot as plt


def load(path: str) -> list[dict]:
    with open(path, "r", newline="", encoding="utf-8-sig") as handle:
        return list(csv.DictReader(handle))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--light", default="data/calibration/light_20261120_144935_204199.csv")
    parser.add_argument("--dark", default="data/calibration/dark_20261120_145031_658054.csv")
    parser.add_argument("--output", default="assets")
    args = parser.parse_args()

    light = load(args.light)
    dark = load(args.dark)
    out = Path(args.output); out.mkdir(parents=True, exist_ok=True)

    l_shutter = [int(r["shutter"]) for r in light]
    d_shutter = [int(r["shutter"]) for r in dark]
    l_time = [float(r["time"]) for r in light]
    d_time = [float(r["time"]) for r in dark]
    l_median = [float(r["median"]) for r in light]
    d_median = [float(r["median"]) for r in dark]

    fig, ax = plt.subplots(figsize=(8, 5))
    ax.hist(l_shutter, bins=20, alpha=0.65, label="Light", color="tab:blue")
    ax.hist(d_shutter, bins=20, alpha=0.65, label="Dark", color="tab:red")
    ax.axvline(4620, color="black", linestyle="--", label="Midpoint threshold 4620")
    ax.axvline(4000, color="tab:green", linestyle=":", label="Candidate exit DARK 4000")
    ax.axvline(5000, color="tab:orange", linestyle=":", label="Candidate entry DARK 5000")
    ax.set_xlabel("motion.shutter clock cycles")
    ax.set_ylabel("Samples")
    ax.set_title("Real Flow Deck calibration - 20 November 2026")
    ax.legend(); ax.grid(alpha=0.25)
    fig.tight_layout(); fig.savefig(out / "calibration_histogram.png", dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 5))
    ax.plot(l_time, l_shutter, alpha=0.35, label="Light raw")
    ax.plot(d_time, d_shutter, alpha=0.35, label="Dark raw")
    ax.plot(l_time, l_median, linewidth=1.8, label="Light median")
    ax.plot(d_time, d_median, linewidth=1.8, label="Dark median")
    ax.axhline(4620, color="black", linestyle="--", label="Midpoint 4620")
    ax.axhline(4000, color="tab:green", linestyle=":", label="Exit DARK 4000")
    ax.axhline(5000, color="tab:orange", linestyle=":", label="Entry DARK 5000")
    ax.set_xlabel("Recording time (s)")
    ax.set_ylabel("motion.shutter clock cycles")
    ax.set_title("Raw and five-sample median readings")
    ax.legend(ncol=3); ax.grid(alpha=0.25)
    fig.tight_layout(); fig.savefig(out / "calibration_time_series.png", dpi=150)
    plt.close(fig)

    print("Saved calibration_histogram.png and calibration_time_series.png to", out)


if __name__ == "__main__":
    main()
