#!/usr/bin/env python3
"""Measure live RTX LiDAR geometry and angular observability."""

from __future__ import annotations

import argparse
import csv
import json
import math
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/lidar_observability"


def stamp(message):
    return float(message.header.stamp.sec) + float(
        message.header.stamp.nanosec
    ) * 1e-9


def summarize(points):
    ranges = np.linalg.norm(points, axis=1)
    azimuth = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
    elevation = np.degrees(
        np.arctan2(points[:, 2], np.linalg.norm(points[:, :2], axis=1))
    )
    horizontal_bins = np.floor((azimuth + 180.0) / 2.0).astype(int)
    vertical_bins = np.floor((elevation + 90.0) / 2.0).astype(int)
    return {
        "points": int(len(points)),
        "finite": int(np.isfinite(points).all(axis=1).sum()),
        "near_self_0p7m": int((ranges < 0.7).sum()),
        "range_p05_m": float(np.percentile(ranges, 5)),
        "range_p50_m": float(np.percentile(ranges, 50)),
        "range_p95_m": float(np.percentile(ranges, 95)),
        "range_max_m": float(ranges.max()),
        "x_min_m": float(points[:, 0].min()),
        "x_max_m": float(points[:, 0].max()),
        "y_min_m": float(points[:, 1].min()),
        "y_max_m": float(points[:, 1].max()),
        "z_min_m": float(points[:, 2].min()),
        "z_max_m": float(points[:, 2].max()),
        "horizontal_unique_2deg": int(np.unique(horizontal_bins).size),
        "horizontal_coverage_fraction": float(
            np.unique(horizontal_bins).size / 180.0
        ),
        "vertical_unique_2deg": int(np.unique(vertical_bins).size),
        "vertical_coverage_fraction": float(
            np.unique(vertical_bins).size / 90.0
        ),
        "elevation_p05_deg": float(np.percentile(elevation, 5)),
        "elevation_p50_deg": float(np.percentile(elevation, 50)),
        "elevation_p95_deg": float(np.percentile(elevation, 95)),
        "below_horizon_fraction": float((elevation < 0.0).mean()),
        "above_horizon_fraction": float((elevation > 0.0).mean()),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=20)
    parser.add_argument("--timeout", type=float, default=60.0)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node(
        "v015_4_lidar_observability",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    messages = []

    def callback(message):
        if len(messages) < args.frames:
            messages.append(message)

    node.create_subscription(
        PointCloud2, "/sentry/lidar/points", callback, 10
    )
    deadline = node.get_clock().now().nanoseconds + int(
        args.timeout * 1e9
    )
    while rclpy.ok() and len(messages) < args.frames:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.get_clock().now().nanoseconds > deadline:
            break
    if len(messages) < 5:
        raise RuntimeError(f"only {len(messages)} LiDAR frames received")

    rows = []
    point_arrays = []
    for message in messages:
        points = point_cloud2.read_points_numpy(
            message, field_names=("x", "y", "z"), skip_nans=True
        ).astype(float)
        if not len(points):
            continue
        point_arrays.append(points)
        row = {
            "sim_stamp_s": stamp(message),
            "frame_id": message.header.frame_id,
            **summarize(points),
        }
        rows.append(row)
    with (OUTPUT / "FRAME_STATS.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=rows[0].keys(),
            lineterminator="\n",
        )
        writer.writeheader()
        writer.writerows(rows)
    all_points = np.vstack(point_arrays)
    aggregate = summarize(all_points)
    frames = len(rows)
    result = {
        "schema": "TAIHE-SENTRY-V0154-LIDAR-OBSERVABILITY-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": "V015_4_LIDAR_OBSERVABILITY_MEASURED",
        "frames": frames,
        "aggregate_points": int(len(all_points)),
        "mean_points_per_frame": float(
            np.mean([row["points"] for row in rows])
        ),
        "aggregate": aggregate,
        "frame_summary": {
            "horizontal_coverage_fraction": {
                "mean": float(
                    np.mean(
                        [
                            row["horizontal_coverage_fraction"]
                            for row in rows
                        ]
                    )
                )
            },
            "vertical_coverage_fraction": {
                "mean": float(
                    np.mean(
                        [
                            row["vertical_coverage_fraction"]
                            for row in rows
                        ]
                    )
                )
            },
            "near_self_fraction": float(
                np.mean(
                    [
                        row["near_self_0p7m"] / row["points"]
                        for row in rows
                    ]
                )
            ),
        },
        "historical_num_rays_ab": {
            "baseline_500_mean_points": 10003.276923076923,
            "candidate_1000_mean_points": 10003.25,
            "candidate_2000_mean_points": 10020.716417910447,
            "conclusion": (
                "changing numRaysPerLine did not materially change the "
                "loaded RTX surrogate scan profile"
            ),
        },
        "interpretation": (
            "The RTX sensor is a rotary engineering surrogate. Its actual "
            "angular sampling profile, not the editable numRaysPerLine "
            "attribute, limits the observable footprint. No installation "
            "transform was changed."
        ),
        "frame_csv": str(OUTPUT / "FRAME_STATS.csv"),
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result, indent=2, allow_nan=False))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
