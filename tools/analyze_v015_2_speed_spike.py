#!/usr/bin/env python3
"""Classify the historical 1.068 m/s spike from synchronized logs."""

from __future__ import annotations

import csv
import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "runs/v014_1_speed/RESULT.json"
OUTPUT = ROOT / "runs/speed_spike"


def numeric(rows, key):
    return np.asarray(
        [
            float(row[key])
            for row in rows
            if row.get(key) not in (None, "", "None")
        ],
        dtype=float,
    )


def main():
    data = json.loads(RUN.read_text(encoding="utf-8"))
    stages = []
    for stage in data["stages"]:
        rows = list(csv.DictReader(open(stage["spike_csv"], encoding="utf-8")))
        position = numeric(rows, "position_diff_speed_m_s")
        truth = numeric(rows, "ground_truth_twist_speed_m_s")
        physx = numeric(rows, "physx_root_speed_m_s")
        wheel = numeric(rows, "wheel_odom_speed_m_s")
        target = float(stage["target_m_s"])
        spike_rows = [
            index
            for index, value in enumerate(position)
            if value > max(0.70, 1.5 * target)
        ]
        stages.append(
            {
                "target_m_s": target,
                "position_diff_mean_m_s": float(position.mean()),
                "position_diff_p95_m_s": float(
                    np.percentile(position, 95)
                ),
                "position_diff_peak_m_s": float(position.max()),
                "ground_truth_twist_peak_m_s": float(truth.max()),
                "physx_root_mean_m_s": float(physx.mean()),
                "physx_root_steady_speed_m_s": stage.get(
                    "physx_root_steady_speed_m_s"
                ),
                "physx_root_p95_m_s": float(np.percentile(physx, 95)),
                "physx_root_peak_m_s": float(physx.max()),
                "wheel_odom_peak_m_s": float(wheel.max()),
                "position_spike_sample_count": len(spike_rows),
                "position_spike_indices": spike_rows,
                "spike_csv": stage["spike_csv"],
            }
        )
    stage_500 = next(
        row for row in stages if row["target_m_s"] == 0.5
    )
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-SPEED-SPIKE-ROOT-CAUSE-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": "V015_2_SPEED_SPIKE_ROOT_CAUSE_IDENTIFIED",
        "historical_spike_m_s": 1.0682037495294734,
        "stages": stages,
        "root_cause": {
            "primary": "GROUND_TRUTH_POSITION_DIFFERENCE_SAMPLE_ARTIFACT",
            "detail": (
                "The historical position-difference series contains repeated "
                "pose samples followed by a two-sample displacement at a "
                "one-sample timestamp interval. The same frame's PhysX root "
                "velocity remains continuous."
            ),
            "secondary": "OLD_1P07_WHEEL_SLIP_COMPENSATION",
            "secondary_detail": (
                "Before recalibration the physical root speed at 0.5 m/s "
                "command was about 0.533 m/s, consistent with the old 1.07 "
                "compensation. The compensation was changed to 1.00 based on "
                "measured PhysX root velocity."
            ),
            "control_overshoot_retained": True,
        },
        "correction": {
            "ground_truth_twist": (
                "time-windowed displacement over at least 50 ms; duplicates "
                "do not reset the reference sample"
            ),
            "authoritative_physical_velocity": (
                "/sentry/physx/root_twist from Articulation root velocities"
            ),
            "wheel_slip_compensation_before": 1.07,
            "wheel_slip_compensation_after": 1.00,
            "raw_position_difference_retained": True,
        },
        "current_0p5_measurement": {
            "physical_steady_m_s": stage_500[
                "physx_root_steady_speed_m_s"
            ],
            "physical_p95_m_s": stage_500["physx_root_p95_m_s"],
            "physical_peak_m_s": stage_500["physx_root_peak_m_s"],
            "position_diff_peak_retained_m_s": stage_500[
                "position_diff_peak_m_s"
            ],
        },
        "checks": {
            "all_four_speed_stages": len(stages) == 4,
            "physical_peak_below_0p55_at_0p5": (
                stage_500["physx_root_peak_m_s"] <= 0.55
            ),
            "physical_steady_within_0p45_to_0p55": (
                0.45
                <= stage_500["physx_root_steady_speed_m_s"]
                <= 0.55
            ),
            "raw_measurement_spike_retained": (
                stage_500["position_diff_peak_m_s"] > 0.70
            ),
        },
    }
    if not all(result["checks"].values()):
        result["status"] = "V015_2_SPEED_SPIKE_ANALYSIS_FAIL"
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
