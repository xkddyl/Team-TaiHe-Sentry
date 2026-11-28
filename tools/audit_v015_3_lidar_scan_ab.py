#!/usr/bin/env python3
"""Measure one static RTX LiDAR configuration for V015.3 A/B testing."""

from __future__ import annotations

import argparse
import json
import statistics
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/lidar_scan_ab"


def stamp_seconds(message):
    return (
        float(message.header.stamp.sec)
        + float(message.header.stamp.nanosec) * 1.0e-9
    )


def matrix_from_transform(message: TransformStamped):
    translation = message.transform.translation
    rotation = message.transform.rotation
    x, y, z, w = (
        float(rotation.x),
        float(rotation.y),
        float(rotation.z),
        float(rotation.w),
    )
    norm = np.linalg.norm([x, y, z, w])
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    matrix = np.eye(4)
    matrix[:3, :3] = np.array(
        [
            [
                1 - 2 * (y * y + z * z),
                2 * (x * y - z * w),
                2 * (x * z + y * w),
            ],
            [
                2 * (x * y + z * w),
                1 - 2 * (x * x + z * z),
                2 * (y * z - x * w),
            ],
            [
                2 * (x * z - y * w),
                2 * (y * z + x * w),
                1 - 2 * (x * x + y * y),
            ],
        ]
    )
    matrix[:3, 3] = [
        float(translation.x),
        float(translation.y),
        float(translation.z),
    ]
    return matrix


def interval_rate(stamps):
    if len(stamps) < 2:
        return 0.0
    span = stamps[-1] - stamps[0]
    return (len(stamps) - 1) / span if span > 0.0 else 0.0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--label", required=True)
    parser.add_argument("--seconds", type=float, default=20.0)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = rclpy.create_node(
        "v015_3_lidar_scan_ab",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    sensor_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=10,
    )
    reliable_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=20,
    )
    transforms = deque(maxlen=500)
    clouds = []
    stats_rows = []

    node.create_subscription(
        TFMessage,
        "/tf",
        lambda message: transforms.extend(
            transform
            for transform in message.transforms
            if transform.child_frame_id == "mid360_link"
        ),
        reliable_qos,
    )
    node.create_subscription(
        TFMessage,
        "/tf_static",
        lambda message: transforms.extend(
            transform
            for transform in message.transforms
            if transform.child_frame_id == "mid360_link"
        ),
        QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
        ),
    )

    def on_cloud(message):
        if len(clouds) < 500:
            clouds.append(message)

    node.create_subscription(
        PointCloud2,
        "/sentry/lidar/points",
        on_cloud,
        sensor_qos,
    )
    node.create_subscription(
        String,
        "/sentry/fusion/lidar_projection/stats",
        lambda message: stats_rows.append(json.loads(message.data)),
        reliable_qos,
    )

    started = time.monotonic()
    while time.monotonic() - started < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.05)

    if not clouds:
        raise RuntimeError("no LiDAR messages received")
    points_per_frame = []
    azimuth_coverage = []
    elevation_coverage = []
    all_odom_points = []
    first_xyz = None
    fields = sorted(field.name for field in clouds[0].fields)
    for cloud in clouds:
        xyz = point_cloud2.read_points_numpy(
            cloud,
            field_names=("x", "y", "z"),
            skip_nans=True,
        ).astype(np.float64)
        finite = np.isfinite(xyz).all(axis=1)
        xyz = xyz[finite]
        points_per_frame.append(len(xyz))
        if first_xyz is None:
            first_xyz = xyz
        if not len(xyz):
            azimuth_coverage.append(0.0)
            elevation_coverage.append(0.0)
            continue
        ranges = np.linalg.norm(xyz, axis=1)
        valid = ranges > 0.05
        azimuth = np.degrees(np.arctan2(xyz[valid, 1], xyz[valid, 0]))
        elevation = np.degrees(
            np.arctan2(
                xyz[valid, 2],
                np.hypot(xyz[valid, 0], xyz[valid, 1]),
            )
        )
        azimuth_coverage.append(
            np.unique(np.floor((azimuth + 180.0) / 2.0)).size / 180.0
        )
        elevation_coverage.append(
            np.unique(np.floor((elevation + 90.0) / 2.0)).size / 180.0
        )
        cloud_stamp = Time.from_msg(cloud.header.stamp)
        candidate = None
        for transform in reversed(transforms):
            candidate_stamp = (
                float(transform.header.stamp.sec)
                + float(transform.header.stamp.nanosec) * 1.0e-9
            )
            if abs(candidate_stamp - stamp_seconds(cloud)) <= 0.06:
                candidate = transform
                break
        if candidate is not None:
            matrix = matrix_from_transform(candidate)
            odom_points = xyz @ matrix[:3, :3].T + matrix[:3, 3]
            height = odom_points[:, 2]
            band = (height >= 0.12) & (height <= 1.5)
            all_odom_points.append(odom_points[band])

    cloud_stamps = [stamp_seconds(cloud) for cloud in clouds]
    wall_rate = interval_rate(
        np.linspace(started, time.monotonic(), len(clouds)).tolist()
    )
    visible = [
        float(row.get("camera_visible_point_count", 0))
        for row in stats_rows
    ]
    inside = [
        float(row.get("points_inside_image", 0))
        for row in stats_rows
    ]
    if all_odom_points:
        occupied = np.concatenate(all_odom_points)
        cells = np.unique(
            np.floor(occupied[:, :2] / 0.1).astype(np.int64),
            axis=0,
        )
        occupancy_cells = len(cells)
    else:
        occupancy_cells = 0
    payload = {
        "schema": "S-ROS-FUSION-01-V015-3-LIDAR-SCAN-AB-001",
        "label": args.label,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "duration_wall_s": time.monotonic() - started,
        "cloud_frames": len(clouds),
        "point_fields": fields,
        "frame_id": clouds[0].header.frame_id,
        "first_cloud_stamp_s": cloud_stamps[0],
        "last_cloud_stamp_s": cloud_stamps[-1],
        "simulation_stamp_rate_hz": interval_rate(cloud_stamps),
        "wall_frame_rate_hz_observed": wall_rate,
        "points_per_frame": {
            "mean": float(statistics.mean(points_per_frame)),
            "minimum": int(min(points_per_frame)),
            "maximum": int(max(points_per_frame)),
        },
        "horizontal_coverage_fraction_2deg_bins": float(
            statistics.mean(azimuth_coverage)
        ),
        "vertical_coverage_fraction_2deg_bins": float(
            statistics.mean(elevation_coverage)
        ),
        "world_horizontal_075_to_1p50m_unique_0p1m_cells": occupancy_cells,
        "cloud_xyz_bounds_m": {
            "minimum": np.min(first_xyz, axis=0).tolist(),
            "maximum": np.max(first_xyz, axis=0).tolist(),
        },
        "fusion_projection": {
            "samples": len(stats_rows),
            "mean_visible_points": float(np.mean(visible)) if visible else 0.0,
            "mean_points_inside_image": (
                float(np.mean(inside)) if inside else 0.0
            ),
        },
        "scan_truth_note": (
            "RTX rotary surrogate only. No Livox non-repetitive path or "
            "per-point deskew is claimed."
        ),
    }
    (OUTPUT / f"{args.label}.json").write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    np.save(OUTPUT / f"{args.label}_first_frame.npy", first_xyz)
    print(json.dumps(payload))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
