#!/usr/bin/env python3
"""Validate strict temporal association across the captured fusion products."""

from __future__ import annotations

import argparse
import json
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SESSION = ROOT / "runs/v015_2_dynamic_fusion/v015_2_dynamic_session_001"
STAMP_FIELDS = (
    "raw_stamp_s",
    "overlay_stamp_s",
    "depth_stamp_s",
    "projection_only_stamp_s",
    "mask_stamp_s",
    "cloud_stamp_s",
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--session", type=Path, default=DEFAULT_SESSION)
    args = parser.parse_args()
    capture = json.loads(
        (args.session / "RESULT.json").read_text(encoding="utf-8")
    )
    rows = []
    for record in capture.get("records", []):
        snapshot = record["snapshot"]
        stamps = [
            snapshot.get(field)
            for field in STAMP_FIELDS
        ]
        finite_stamps = [float(value) for value in stamps if value is not None]
        spread = (
            max(finite_stamps) - min(finite_stamps)
            if finite_stamps
            else None
        )
        stats = snapshot.get("stats", {})
        rows.append(
            {
                "state": record["state"],
                "fusion_id": stats.get("fusion_id"),
                "stamps_complete": len(finite_stamps) == len(STAMP_FIELDS),
                "product_stamp_spread_s": spread,
                "image_lidar_delta_s": stats.get("image_delta_s"),
                "tf_quality_camera": stats.get("tf_quality_camera"),
                "tf_quality_lidar": stats.get("tf_quality_lidar"),
                "strict_temporal_mode": stats.get("strict_temporal_mode"),
                "approximate_fallback_lookups": stats.get(
                    "approximate_fallback_lookups"
                ),
                "tf_clamped_lookups": stats.get("tf_clamped_lookups"),
                "max_tf_lookup_lag_s_observed": stats.get(
                    "max_tf_lookup_lag_s_observed"
                ),
                "ground_truth_path_m": snapshot.get(
                    "ground_truth_motion", {}
                ).get("planar_path_m"),
                "ground_truth_average_speed_m_s": snapshot.get(
                    "ground_truth_motion", {}
                ).get("average_speed_m_s"),
            }
        )
    strict_values = [
        row["strict_temporal_mode"] for row in rows
    ]
    quality_values = {
        row["tf_quality_camera"] for row in rows
    } | {
        row["tf_quality_lidar"] for row in rows
    }
    checks = {
        "all_15_states_captured": len(rows) == 15,
        "all_product_stamps_present": all(
            row["stamps_complete"] for row in rows
        ),
        "product_fusion_id_present": all(
            isinstance(row["fusion_id"], int) for row in rows
        ),
        "product_timestamp_spread_at_most_0p21_s": all(
            row["product_stamp_spread_s"] is not None
            and row["product_stamp_spread_s"] <= 0.21
            for row in rows
        ),
        "image_lidar_delta_at_most_0p21_s": all(
            row["image_lidar_delta_s"] is not None
            and row["image_lidar_delta_s"] <= 0.21
            for row in rows
        ),
        "strict_mode_enabled": all(value is True for value in strict_values),
        "no_approximate_fallback": all(
            int(row["approximate_fallback_lookups"] or 0) == 0
            and int(row["tf_clamped_lookups"] or 0) == 0
            for row in rows
        ),
        "tf_quality_exact_or_interpolated": quality_values
        <= {"EXACT_TIME", "INTERPOLATED"},
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-DYNAMIC-SYNC-VALIDATION-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_2_DYNAMIC_SYNC_VALIDATION_PASS"
            if all(checks.values())
            else "V015_2_DYNAMIC_SYNC_VALIDATION_FAIL"
        ),
        "capture": str(args.session / "RESULT.json"),
        "reference_frame": "odom",
        "strict_temporal_mode": True,
        "maximum_allowed_product_spread_s": 0.21,
        "maximum_observed_product_spread_s": max(
            row["product_stamp_spread_s"] for row in rows
        ),
        "maximum_observed_image_lidar_delta_s": max(
            row["image_lidar_delta_s"] for row in rows
        ),
        "tf_quality_values": sorted(quality_values),
        "checks": checks,
        "rows": rows,
        "dynamic_pixel_rms": "BLOCKED",
        "dynamic_pixel_rms_reason": (
            "No independent moving point/image correspondence or measured "
            "camera projection reference was captured."
        ),
    }
    (args.session / "SYNC_VALIDATION.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
