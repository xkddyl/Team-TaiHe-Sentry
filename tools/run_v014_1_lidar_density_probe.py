#!/usr/bin/env python3
"""Measure LiDAR density, sensor rate and fusion coverage for an A/B run."""

from __future__ import annotations

import argparse
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import String


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v014_1_fusion/density_probe"


def stamp(message: PointCloud2 | Image) -> float:
    return (
        float(message.header.stamp.sec)
        + float(message.header.stamp.nanosec) * 1.0e-9
    )


def rate(stamps: list[float]) -> float:
    if len(stamps) < 2:
        return 0.0
    span = stamps[-1] - stamps[0]
    return (len(stamps) - 1) / span if span > 0 else 0.0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--label", default="candidate")
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node(
        "v014_1_lidar_density_probe",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    sensor_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=30,
    )
    reliable_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=30,
    )
    lidar_rows = []
    stats_rows = []
    camera_stamps = []
    colored_stamps = []
    projection_stamps = []
    node.create_subscription(
        PointCloud2,
        "/sentry/lidar/points",
        lambda message: lidar_rows.append(
            (stamp(message), int(message.width), len(message.data))
        ),
        sensor_qos,
    )
    node.create_subscription(
        Image,
        "/sentry/camera/image_raw",
        lambda message: camera_stamps.append(stamp(message)),
        sensor_qos,
    )
    node.create_subscription(
        PointCloud2,
        "/sentry/fusion/colored_points",
        lambda message: colored_stamps.append(stamp(message)),
        reliable_qos,
    )
    node.create_subscription(
        Image,
        "/sentry/fusion/lidar_projection/image",
        lambda message: projection_stamps.append(stamp(message)),
        reliable_qos,
    )

    def on_stats(message):
        try:
            stats_rows.append(json.loads(message.data))
        except json.JSONDecodeError:
            pass

    node.create_subscription(
        String,
        "/sentry/fusion/lidar_projection/stats",
        on_stats,
        reliable_qos,
    )
    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    cloud_points = [row[1] for row in lidar_rows]
    deltas = [
        row.get("image_delta_s")
        for row in stats_rows
        if row.get("image_delta_s") is not None
    ]
    processing = [
        row.get("processing_ms")
        for row in stats_rows
        if row.get("processing_ms") is not None
    ]
    visible = [
        row.get("visible_colored_points", 0) for row in stats_rows
    ]
    inside = [row.get("points_inside_image", 0) for row in stats_rows]
    ratio = [row.get("projection_ratio", 0.0) for row in stats_rows]
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-LIDAR-DENSITY-PROBE-001",
        "label": args.label,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "duration_s": args.seconds,
        "message_counts": {
            "lidar": len(lidar_rows),
            "camera": len(camera_stamps),
            "colored": len(colored_stamps),
            "projection": len(projection_stamps),
            "stats": len(stats_rows),
        },
        "rates_hz": {
            "lidar": rate([row[0] for row in lidar_rows]),
            "camera": rate(camera_stamps),
            "colored": rate(colored_stamps),
            "projection": rate(projection_stamps),
            "stats": rate(
                [
                    float(row.get("cloud_stamp_s", 0.0))
                    for row in stats_rows
                ]
            ),
        },
        "lidar_points": {
            "mean": float(np.mean(cloud_points)) if cloud_points else 0.0,
            "minimum": int(min(cloud_points)) if cloud_points else 0,
            "maximum": int(max(cloud_points)) if cloud_points else 0,
        },
        "projection": {
            "mean_visible_points": float(np.mean(visible)) if visible else 0.0,
            "mean_inside_points": float(np.mean(inside)) if inside else 0.0,
            "mean_projection_ratio": float(np.mean(ratio)) if ratio else 0.0,
            "mean_image_delta_s": float(np.mean(deltas)) if deltas else 0.0,
            "max_image_delta_s": float(np.max(deltas)) if deltas else 0.0,
            "mean_processing_ms": float(np.mean(processing))
            if processing
            else 0.0,
            "p95_processing_ms": float(np.percentile(processing, 95))
            if processing
            else 0.0,
        },
        "samples": {
            "lidar_width": cloud_points,
            "visible_points": visible,
            "points_inside_image": inside,
            "image_delta_s": deltas,
        },
    }
    output = OUTPUT / f"{args.label}.json"
    output.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
