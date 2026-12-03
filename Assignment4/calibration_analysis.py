"""Offline calibration analysis for motion.shutter measurements."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from statistics import median
import numpy as np


def load_shutter_csv(path: str) -> np.ndarray:
    values = []
    with open(path, "r", newline="") as handle:
        reader = csv.DictReader(handle)
        column = "shutter" if "shutter" in (reader.fieldnames or []) else None
        if column is None:
            raise ValueError(f"No shutter column in {path}")
        for row in reader:
            try:
                values.append(float(row[column]))
            except (TypeError, ValueError):
                continue
    return np.asarray([v for v in values if np.isfinite(v) and v > 0 and v < 65535], dtype=float)


def summarize(values: np.ndarray) -> dict:
    if values.size == 0:
        return {"count": 0, "median": None, "mean": None, "q25": None, "q75": None,
                "spread_iqr": None, "min": None, "max": None, "standard_deviation": None,
                "saturated_count_8191": 0}
    q25, q75 = np.percentile(values, [25, 75])
    return {"count": int(values.size), "median": float(median(values)),
            "mean": float(np.mean(values)), "q25": float(q25), "q75": float(q75),
            "spread_iqr": float(q75 - q25), "min": float(values.min()), "max": float(values.max()),
            "standard_deviation": float(np.std(values, ddof=0)),
            "saturated_count_8191": int(np.count_nonzero(values == 8191))}


def analyse(light_path: str, dark_path: str, output_dir: str) -> dict:
    light = load_shutter_csv(light_path)
    dark = load_shutter_csv(dark_path)
    if light.size == 0 or dark.size == 0:
        raise ValueError("Both light and dark calibration samples are required")

    light_median = float(median(light))
    dark_median = float(median(dark))
    threshold = (light_median + dark_median) / 2.0
    overlap = max(light.min(), dark.min()) <= min(light.max(), dark.max())
    reliable = not overlap or (max(light_median, dark_median) - min(light_median, dark_median) > 0)

    light_classes = ["LIGHT" if v < threshold else "DARK" if v >= threshold else "UNKNOWN" for v in light]
    dark_conservative = ["UNKNOWN" if v >= 8191 else "DARK" if v >= threshold else "LIGHT" for v in dark]
    dark_accept_saturated = ["DARK" if v >= threshold else "LIGHT" for v in dark]
    result = {"light": summarize(light), "dark": summarize(dark),
              "threshold_midpoint": threshold,
              "preliminary_entry_dark": 5000.0,
              "preliminary_exit_dark": 4000.0,
              "dark_higher": bool(dark_median > light_median),
              "range_overlap_observed": bool(overlap),
              "reliable_preliminary": bool(reliable and not overlap),
              "light_classification": {"LIGHT": light_classes.count("LIGHT"),
                                       "DARK": light_classes.count("DARK"),
                                       "UNKNOWN": light_classes.count("UNKNOWN")},
              "dark_classification_conservative": {"LIGHT": dark_conservative.count("LIGHT"),
                                                   "DARK": dark_conservative.count("DARK"),
                                                   "UNKNOWN": dark_conservative.count("UNKNOWN")},
              "dark_classification_accept_saturated": {"LIGHT": dark_accept_saturated.count("LIGHT"),
                                                       "DARK": dark_accept_saturated.count("DARK"),
                                                       "UNKNOWN": dark_accept_saturated.count("UNKNOWN")},
              "saturation_count": int(np.count_nonzero(dark == 8191)),
              "saturation_fraction": float(np.mean(dark == 8191)),
              "recording_files": {"light": str(light_path), "dark": str(dark_path)}}
    (Path(output_dir) / "calibration.json").write_text(json.dumps(result, indent=2), encoding="utf-8")

    try:
        import matplotlib.pyplot as plt
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 4))
        ax1.hist(light, bins=min(20, max(5, light.size // 5)), alpha=0.7, label="Light")
        ax1.hist(dark, bins=min(20, max(5, dark.size // 5)), alpha=0.7, label="Dark")
        ax1.axvline(threshold, color="k", linestyle="--", label="Midpoint threshold")
        ax1.set_xlabel("motion.shutter"); ax1.set_ylabel("Samples")
        ax1.legend(); ax1.grid(alpha=0.3)
        ax2.plot(light, "o", label="Light")
        ax2.plot(dark, "o", label="Dark")
        ax2.axhline(threshold, color="k", linestyle="--")
        ax2.set_xlabel("Sample"); ax2.set_ylabel("motion.shutter")
        ax2.legend(); ax2.grid(alpha=0.3)
        fig.tight_layout(); fig.savefig(Path(output_dir) / "calibration_histograms.png", dpi=150)
        plt.close(fig)
    except ImportError:
        pass
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--light", required=True)
    parser.add_argument("--dark", required=True)
    parser.add_argument("--output", default="data/calibration")
    args = parser.parse_args()
    print(json.dumps(analyse(args.light, args.dark, args.output), indent=2))


if __name__ == "__main__":
    main()
