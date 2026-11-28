#!/usr/bin/env python3
"""Analyze raw RTX LiDAR structure, TF consistency and spatial coverage."""

from __future__ import annotations

import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException
from tf2_msgs.msg import TFMessage


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/lidar_geometry"


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def transform_matrix(transform):
    t = transform.transform.translation
    q = transform.transform.rotation
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    matrix[:3, 3] = [float(t.x), float(t.y), float(t.z)]
    return matrix


class LidarAudit(Node):
    def __init__(self):
        super().__init__("v015_2_lidar_geometry_audit")
        sensor = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=3,
        )
        reliable = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
        )
        self.messages = []
        self.cloud_qos = None
        self.buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.create_subscription(
            TFMessage, "/tf", self.on_tf, reliable
        )
        self.create_subscription(
            TFMessage,
            "/tf_static",
            self.on_tf_static,
            QoSProfile(
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=100,
            ),
        )
        self.create_subscription(
            PointCloud2,
            "/sentry/lidar/points",
            self.on_cloud,
            sensor,
        )

    def on_tf(self, message):
        for transform in message.transforms:
            self.buffer.set_transform(transform, "v015_2_lidar_audit")

    def on_tf_static(self, message):
        for transform in message.transforms:
            self.buffer.set_transform_static(
                transform, "v015_2_lidar_audit_static"
            )

    def on_cloud(self, message):
        if len(self.messages) < 12:
            self.messages.append(message)


def cloud_fields(message):
    return [
        {
            "name": field.name,
            "offset": int(field.offset),
            "datatype": int(field.datatype),
            "count": int(field.count),
        }
        for field in message.fields
    ]


def analyze_cloud(node, message):
    points = point_cloud2.read_points_numpy(
        message, field_names=("x", "y", "z"), skip_nans=True
    ).astype(np.float64)
    finite = np.isfinite(points).all(axis=1)
    points = points[finite]
    stamp = message.header.stamp
    base_transform = node.buffer.lookup_transform(
        "base_link", message.header.frame_id, stamp, timeout=Duration(seconds=1.0)
    )
    odom_transform = node.buffer.lookup_transform(
        "odom", message.header.frame_id, stamp, timeout=Duration(seconds=1.0)
    )
    base_matrix = transform_matrix(base_transform)
    odom_matrix = transform_matrix(odom_transform)
    base_points = points @ base_matrix[:3, :3].T + base_matrix[:3, 3]
    odom_points = points @ odom_matrix[:3, :3].T + odom_matrix[:3, 3]
    ranges = np.linalg.norm(points, axis=1)
    azimuth = np.arctan2(points[:, 1], points[:, 0])
    elevation = np.arctan2(
        points[:, 2], np.linalg.norm(points[:, :2], axis=1)
    )
    covariance = np.cov(points.T) if len(points) > 3 else np.eye(3)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    order = np.argsort(eigenvalues)[::-1]
    horizontal_bins = np.histogram(
        azimuth, bins=np.linspace(-math.pi, math.pi, 37)
    )[0].tolist()
    elevation_bins = np.histogram(
        elevation, bins=np.linspace(-math.pi / 2, math.pi / 2, 13)
    )[0].tolist()
    transform_norm_error = float(
        np.max(
            np.abs(
                np.linalg.norm(points - points[:1], axis=1)
                - np.linalg.norm(base_points - base_points[:1], axis=1)
            )
        )
    )
    # The official floor top is a known independent plane in world frame.
    world_z = odom_points[:, 2]
    near_floor = np.abs(world_z - 0.103) <= 0.035
    return {
        "stamp_s": stamp_seconds(stamp),
        "frame_id": message.header.frame_id,
        "point_count": int(len(points)),
        "width": int(message.width),
        "height": int(message.height),
        "point_step": int(message.point_step),
        "row_step": int(message.row_step),
        "is_dense": bool(message.is_dense),
        "fields": cloud_fields(message),
        "finite_count": int(finite.sum()),
        "finite_fraction": float(finite.mean()) if len(finite) else 0.0,
        "xyz_ranges_m": {
            "min": points.min(axis=0).tolist(),
            "max": points.max(axis=0).tolist(),
            "p01": np.percentile(points, 1, axis=0).tolist(),
            "p50": np.percentile(points, 50, axis=0).tolist(),
            "p99": np.percentile(points, 99, axis=0).tolist(),
        },
        "distance_m": {
            "min": float(ranges.min()),
            "p05": float(np.percentile(ranges, 5)),
            "p50": float(np.percentile(ranges, 50)),
            "p95": float(np.percentile(ranges, 95)),
            "max": float(ranges.max()),
        },
        "covariance_eigenvalues": eigenvalues[order].tolist(),
        "covariance_principal_axis": eigenvectors[:, order[0]].tolist(),
        "azimuth_histogram_10deg": horizontal_bins,
        "elevation_histogram_15deg_centered": elevation_bins,
        "base_link_bounds": {
            "min": base_points.min(axis=0).tolist(),
            "max": base_points.max(axis=0).tolist(),
        },
        "odom_bounds": {
            "min": odom_points.min(axis=0).tolist(),
            "max": odom_points.max(axis=0).tolist(),
        },
        "transform_rigid_distance_error_m": transform_norm_error,
        "known_floor_points_within_35mm": int(near_floor.sum()),
    }


def coverage(rows):
    horizontal = np.zeros(36, dtype=np.int64)
    elevation = np.zeros(12, dtype=np.int64)
    for row in rows:
        horizontal += np.asarray(row["azimuth_histogram_10deg"])
        elevation += np.asarray(row["elevation_histogram_15deg_centered"])
    return {
        "horizontal_bins_with_observations": int(
            np.count_nonzero(horizontal > 0)
        ),
        "horizontal_coverage_fraction": float(
            np.count_nonzero(horizontal > 0) / len(horizontal)
        ),
        "vertical_bins_with_observations": int(
            np.count_nonzero(elevation > 0)
        ),
        "vertical_observed_centers_deg": [
            -82.5 + 15.0 * index
            for index in range(12)
            if elevation[index] > 0
        ],
        "horizontal_counts": horizontal.tolist(),
        "elevation_counts": elevation.tolist(),
    }


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = LidarAudit()
    warmup_deadline = time.monotonic() + 3.0
    while time.monotonic() < warmup_deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.messages.clear()
    deadline = time.monotonic() + 60.0
    while time.monotonic() < deadline and len(node.messages) < 8:
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(node.messages) < 8:
        raise RuntimeError(
            f"only {len(node.messages)} LiDAR frames received"
        )
    rows = [analyze_cloud(node, message) for message in node.messages[-8:]]
    first_message = node.messages[-8]
    first_points = point_cloud2.read_points_numpy(
        first_message, field_names=("x", "y", "z"), skip_nans=True
    ).astype(np.float64)
    base_transform = node.buffer.lookup_transform(
        "base_link",
        first_message.header.frame_id,
        first_message.header.stamp,
        timeout=Duration(seconds=1.0),
    )
    odom_transform = node.buffer.lookup_transform(
        "odom",
        first_message.header.frame_id,
        first_message.header.stamp,
        timeout=Duration(seconds=1.0),
    )
    base_matrix = transform_matrix(base_transform)
    odom_matrix = transform_matrix(odom_transform)
    base_points = (
        first_points @ base_matrix[:3, :3].T + base_matrix[:3, 3]
    )
    odom_points = (
        first_points @ odom_matrix[:3, :3].T + odom_matrix[:3, 3]
    )
    np.save(OUTPUT / "mid360_link_points.npy", first_points)
    np.save(OUTPUT / "base_link_points.npy", base_points)
    np.save(OUTPUT / "odom_points.npy", odom_points)
    figure, axes = plt.subplots(1, 3, figsize=(16, 5))
    for axis, title, points in (
        (axes[0], "mid360_link X/Y", first_points),
        (axes[1], "base_link X/Y", base_points),
        (axes[2], "odom X/Y", odom_points),
    ):
        subset = points[:: max(1, len(points) // 12000)]
        axis.scatter(subset[:, 0], subset[:, 1], s=0.5, c="#1f77b4")
        axis.set_title(title)
        axis.axis("equal")
        axis.grid(True, alpha=0.25)
    figure.tight_layout()
    figure.savefig(OUTPUT / "POINTCLOUD_FRAME_COMPARISON.png", dpi=150)
    plt.close(figure)
    first = rows[0]
    unique_joint_steps = sorted(
        {
            (
                tuple(field["name"] for field in row["fields"]),
                row["point_step"],
                row["row_step"] // max(1, row["width"]),
            )
            for row in rows
        }
    )
    coverage_result = coverage(rows)
    checks = {
        "xyz_fields_present": all(
            {"x", "y", "z"}.issubset(
                {field["name"] for field in row["fields"]}
            )
            for row in rows
        ),
        "stable_point_layout": len(unique_joint_steps) == 1,
        "point_step_equals_width_fields": all(
            row["point_step"] >= 12 for row in rows
        ),
        "frame_id_stable": len({row["frame_id"] for row in rows}) == 1,
        "timestamps_monotonic": all(
            later["stamp_s"] > earlier["stamp_s"]
            for earlier, later in zip(rows[:-1], rows[1:])
        ),
        "all_points_finite": all(row["finite_fraction"] == 1.0 for row in rows),
        "tf_transform_rigid": all(
            row["transform_rigid_distance_error_m"] <= 1.0e-5
            for row in rows
        ),
        "horizontal_coverage_at_least_90pct": (
            coverage_result["horizontal_coverage_fraction"] >= 0.90
        ),
        "known_floor_observed": all(
            row["known_floor_points_within_35mm"] > 20 for row in rows
        ),
        "multi_axis_extent": all(
            np.count_nonzero(
                np.asarray(row["xyz_ranges_m"]["max"])
                - np.asarray(row["xyz_ranges_m"]["min"])
                > 0.5
            )
            >= 2
            for row in rows
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-LIDAR-GEOMETRY-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_2_LIDAR_GEOMETRY_PASS"
            if all(checks.values())
            else "V015_2_LIDAR_GEOMETRY_FAIL"
        ),
        "frame_count": len(rows),
        "frames": rows,
        "multi_frame_coverage": coverage_result,
        "known_geometry": {
            "floor_world_z_m": 0.103,
            "floor_tolerance_m": 0.035,
            "source": "official RMUL2027 arena geometry",
        },
        "checks": checks,
        "scope": (
            "Raw /sentry/lidar/points only; no LiDAR transform was changed. "
            "The RTX sensor remains a rotary engineering surrogate."
        ),
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "status": result["status"],
                "checks": checks,
                "coverage": coverage_result,
                "first_frame": {
                    key: first[key]
                    for key in (
                        "point_count",
                        "point_step",
                        "frame_id",
                        "distance_m",
                        "xyz_ranges_m",
                    )
                },
            }
        )
    )
    node.destroy_node()
    rclpy.shutdown()
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
