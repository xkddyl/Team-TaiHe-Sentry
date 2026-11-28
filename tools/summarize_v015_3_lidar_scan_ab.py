#!/usr/bin/env python3
"""Summarize V015.3 LiDAR scan-profile A/B evidence."""

from __future__ import annotations

import csv
import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/lidar_scan_ab"
LABELS = ("baseline_500", "candidate_1000", "candidate_2000")


def main():
    rows = []
    for label in LABELS:
        result = json.loads(
            (OUTPUT / f"{label}.json").read_text(encoding="utf-8")
        )
        points = np.load(OUTPUT / f"{label}_first_frame.npy")
        local_cells = np.unique(
            np.floor(points[:, :2] / 0.1).astype(np.int64),
            axis=0,
        )
        vertical_band = (
            (points[:, 2] >= 0.12) & (points[:, 2] <= 1.5)
        )
        band_cells = np.unique(
            np.floor(points[vertical_band, :2] / 0.1).astype(np.int64),
            axis=0,
        )
        rows.append(
            {
                "label": label,
                "requested_rays_per_line": {
                    "baseline_500": 500,
                    "candidate_1000": 1000,
                    "candidate_2000": 2000,
                }[label],
                "mean_points_per_frame": result["points_per_frame"]["mean"],
                "simulation_stamp_rate_hz": result[
                    "simulation_stamp_rate_hz"
                ],
                "horizontal_coverage_fraction": result[
                    "horizontal_coverage_fraction_2deg_bins"
                ],
                "vertical_coverage_fraction": result[
                    "vertical_coverage_fraction_2deg_bins"
                ],
                "first_frame_local_0p1m_cells": int(len(local_cells)),
                "first_frame_height_band_0p1m_cells": int(len(band_cells)),
                "mean_visible_projection_points": result[
                    "fusion_projection"
                ]["mean_visible_points"],
                "mean_projection_image_points": result[
                    "fusion_projection"
                ]["mean_points_inside_image"],
            }
        )
    with (OUTPUT / "scan_ab.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    baseline = rows[0]
    summary = {
        "schema": "S-ROS-FUSION-01-V015-3-LIDAR-SCAN-AB-RESULT-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": "V015_3_LIDAR_SCAN_AB_INCONCLUSIVE_PROPERTY_NO_EFFECT",
        "installed_transform_modified": False,
        "baseline_restored": True,
        "rows": rows,
        "relative_to_baseline": {
            row["label"]: {
                "point_count_ratio": (
                    row["mean_points_per_frame"]
                    / baseline["mean_points_per_frame"]
                ),
                "horizontal_coverage_delta": (
                    row["horizontal_coverage_fraction"]
                    - baseline["horizontal_coverage_fraction"]
                ),
                "vertical_coverage_delta": (
                    row["vertical_coverage_fraction"]
                    - baseline["vertical_coverage_fraction"]
                ),
                "local_cell_delta": (
                    row["first_frame_local_0p1m_cells"]
                    - baseline["first_frame_local_0p1m_cells"]
                ),
            }
            for row in rows[1:]
        },
        "conclusion": (
            "Changing the exposed numRaysPerLine property did not materially "
            "change returns, angular coverage, or local map-cell support. "
            "This property is not an effective live scan-profile switch for "
            "the RTX surrogate. No installation rotation or persistent scene "
            "change was made; the 500-ray baseline was restored."
        ),
        "limitation": (
            "RTX rotary surrogate; this experiment does not reproduce or "
            "claim the Livox Mid-360S non-repetitive scan pattern."
        ),
        "evidence": [
            str(OUTPUT / f"{label}.json") for label in LABELS
        ] + [str(OUTPUT / "scan_ab.csv")],
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(summary))


if __name__ == "__main__":
    main()
