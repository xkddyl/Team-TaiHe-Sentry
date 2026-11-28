#!/usr/bin/env python3
"""Summarize projection integrity while withholding unavailable pixel truth."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
SESSION = ROOT / "runs/v015_2_dynamic_fusion/v015_2_dynamic_session_001"
OUTPUT = ROOT / "runs/dynamic_projection_accuracy"


def main():
    capture = json.loads(
        (SESSION / "RESULT.json").read_text(encoding="utf-8")
    )
    sync = json.loads(
        (SESSION / "SYNC_VALIDATION.json").read_text(encoding="utf-8")
    )
    static = json.loads(
        (ROOT / "runs/lidar_camera_projection/RESULT.json").read_text(
            encoding="utf-8"
        )
    )
    records = capture.get("records", [])
    stats = [
        record["snapshot"]["stats"]
        for record in records
        if record.get("snapshot", {}).get("stats")
    ]
    visible = [int(row["visible_colored_points"]) for row in stats]
    projection_ratio = [float(row["projection_ratio"]) for row in stats]
    motion_rows = [
        {
            "state": record["state"],
            "command": record.get("command"),
            "path_m": record["snapshot"].get(
                "ground_truth_motion", {}
            ).get("planar_path_m"),
            "average_speed_m_s": record["snapshot"].get(
                "ground_truth_motion", {}
            ).get("average_speed_m_s"),
        }
        for record in records
    ]
    observed_motion = [
        row
        for row in motion_rows
        if row["path_m"] is not None and row["path_m"] > 0.05
    ]
    checks = {
        "dynamic_states_complete": len(records) == 15,
        "strict_temporal_sync_pass": sync.get("status")
        == "V015_2_DYNAMIC_SYNC_VALIDATION_PASS",
        "static_projection_product_pass": static.get("status")
        == "V014_2_LIDAR_CAMERA_PROJECTION_PASS",
        "nonzero_visible_projection": min(visible) > 0,
        "real_motion_observed": len(observed_motion) >= 4,
        "independent_dynamic_pixel_truth_available": False,
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-DYNAMIC-PROJECTION-ACCURACY-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": "V015_2_DYNAMIC_PIXEL_ACCURACY_BLOCKED",
        "capture": str(SESSION / "RESULT.json"),
        "sync_validation": str(SESSION / "SYNC_VALIDATION.json"),
        "static_projection": str(
            ROOT / "runs/lidar_camera_projection/RESULT.json"
        ),
        "checks": checks,
        "dynamic_visible_points": {
            "minimum": min(visible),
            "median": float(np.median(visible)),
            "maximum": max(visible),
        },
        "dynamic_projection_ratio": {
            "minimum": min(projection_ratio),
            "median": float(np.median(projection_ratio)),
            "maximum": max(projection_ratio),
        },
        "maximum_observed_image_lidar_delta_s": sync.get(
            "maximum_observed_image_lidar_delta_s"
        ),
        "maximum_observed_product_spread_s": sync.get(
            "maximum_observed_product_spread_s"
        ),
        "motion_states": motion_rows,
        "dynamic_pixel_rms": None,
        "dynamic_pixel_p95": None,
        "dynamic_pixel_max": None,
        "blocker": (
            "No independent moving point/image correspondence or measured "
            "camera projection reference was captured. Static intrinsic RMS "
            "and calibration-board residual are not dynamic projection error."
        ),
    }
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
