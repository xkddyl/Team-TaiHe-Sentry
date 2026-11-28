#!/usr/bin/env python3
"""Capture synchronized raw, projected, sparse-depth and colored-cloud output."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String


ROOT = Path(__file__).resolve().parents[1]


def stamp_seconds(message):
    stamp = message.header.stamp if hasattr(message, "header") else message
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def image_to_bgr(message):
    channels = {
        "rgb8": 3,
        "bgr8": 3,
        "rgba8": 4,
        "bgra8": 4,
        "mono8": 1,
    }[message.encoding]
    image = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(
        message.height, message.width, channels
    )
    if message.encoding == "rgb8":
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    elif message.encoding == "rgba8":
        image = cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
    elif message.encoding == "bgra8":
        image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    elif channels == 1:
        image = np.repeat(image, 3, axis=2)
    return image


class SnapshotNode(Node):
    def __init__(self):
        super().__init__("v014_2_fusion_snapshot")
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.raw = None
        self.overlay = None
        self.projection_only = None
        self.depth = None
        self.mask = None
        self.cloud = None
        self.visible_cloud = None
        self.raw_cloud = None
        self.info = None
        self.stats = None
        self.create_subscription(
            Image,
            "/sentry/camera/image_raw",
            lambda message: setattr(self, "raw", message),
            qos,
        )
        self.create_subscription(
            Image,
            "/sentry/fusion/lidar_projection/image",
            self.on_overlay,
            qos,
        )
        self.create_subscription(
            Image,
            "/sentry/fusion/sparse_depth/image",
            lambda message: setattr(self, "depth", message),
            qos,
        )
        self.create_subscription(
            Image,
            "/sentry/fusion/projection_only/image",
            lambda message: setattr(self, "projection_only", message),
            qos,
        )
        self.create_subscription(
            Image,
            "/sentry/fusion/sparse_depth/mask",
            lambda message: setattr(self, "mask", message),
            qos,
        )
        self.create_subscription(
            PointCloud2,
            "/sentry/fusion/colored_points",
            lambda message: setattr(self, "cloud", message),
            qos,
        )
        self.create_subscription(
            PointCloud2,
            "/sentry/lidar/points",
            lambda message: setattr(self, "raw_cloud", message),
            qos,
        )
        self.create_subscription(
            PointCloud2,
            "/sentry/fusion/camera_visible_points",
            lambda message: setattr(self, "visible_cloud", message),
            qos,
        )
        self.create_subscription(
            CameraInfo,
            "/sentry/camera/camera_info",
            lambda message: setattr(self, "info", message),
            qos,
        )
        self.create_subscription(
            String,
            "/sentry/fusion/lidar_projection/stats",
            lambda message: setattr(self, "stats", message),
            QoSProfile(
                reliability=QoSReliabilityPolicy.RELIABLE,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=20,
            ),
        )

    def on_overlay(self, message):
        self.overlay = message


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=30.0)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = SnapshotNode()
    try:
        deadline = node.get_clock().now().nanoseconds + int(args.timeout * 1e9)
        while rclpy.ok() and node.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if all(
                item is not None
                for item in (
                    node.raw,
                    node.overlay,
                    node.projection_only,
                    node.depth,
                    node.mask,
                    node.cloud,
                    node.visible_cloud,
                    node.raw_cloud,
                    node.info,
                    node.stats,
                )
            ):
                break
        if any(
            item is None
            for item in (
                node.raw,
                node.overlay,
                node.projection_only,
                node.depth,
                node.mask,
                node.cloud,
                node.visible_cloud,
                node.raw_cloud,
                node.info,
                node.stats,
            )
        ):
            labels = (
                "raw",
                "overlay",
                "projection_only",
                "depth",
                "mask",
                "cloud",
                "visible_cloud",
                "raw_cloud",
                "info",
                "stats",
            )
            missing = [
                label
                for label, item in zip(
                    labels,
                    (
                        node.raw,
                        node.overlay,
                        node.projection_only,
                        node.depth,
                        node.mask,
                        node.cloud,
                        node.visible_cloud,
                        node.raw_cloud,
                        node.info,
                        node.stats,
                    ),
                )
                if item is None
            ]
            raise RuntimeError(
                "timed out waiting for fusion products: "
                + ", ".join(missing)
            )
        raw = image_to_bgr(node.raw)
        overlay = image_to_bgr(node.overlay)
        projection_only = image_to_bgr(node.projection_only)
        depth = np.frombuffer(bytes(node.depth.data), dtype="<f4").reshape(
            node.depth.height, node.depth.width
        )
        mask = np.frombuffer(bytes(node.mask.data), dtype=np.uint8).reshape(
            node.mask.height, node.mask.width
        )
        cv2.imwrite(str(args.output / "raw.png"), raw)
        cv2.imwrite(str(args.output / "overlay.png"), overlay)
        cv2.imwrite(
            str(args.output / "projection_only.png"), projection_only
        )
        np.save(args.output / "sparse_depth.npy", depth)
        cv2.imwrite(str(args.output / "sparse_depth_mask.png"), mask)
        depth_visual = depth.copy()
        finite = np.isfinite(depth_visual)
        if np.any(finite):
            low, high = np.percentile(depth_visual[finite], [2, 98])
            normalized = np.zeros_like(depth_visual, dtype=np.float32)
            normalized[finite] = np.clip(
                (depth_visual[finite] - low) / max(high - low, 1e-6),
                0,
                1,
            )
            colored = cv2.applyColorMap(
                (normalized * 255).astype(np.uint8), cv2.COLORMAP_TURBO
            )
            colored[~finite] = 0
            cv2.imwrite(str(args.output / "sparse_depth.png"), colored)
        points = point_cloud2.read_points_numpy(
            node.cloud, field_names=("x", "y", "z", "rgb"), skip_nans=True
        )
        np.save(args.output / "colored_points.npy", points)
        visible_points = point_cloud2.read_points_numpy(
            node.visible_cloud,
            field_names=("x", "y", "z", "rgb"),
            skip_nans=True,
        )
        np.save(
            args.output / "camera_visible_points.npy", visible_points
        )
        raw_xyz = point_cloud2.read_points_numpy(
            node.raw_cloud, field_names=("x", "y", "z"), skip_nans=True
        )
        np.save(args.output / "lidar_xyz.npy", raw_xyz)
        raw_cloud = point_cloud2.read_points_numpy(
            node.cloud, field_names=("x", "y", "z"), skip_nans=True
        )
        stats = json.loads(node.stats.data)
        record = {
            "raw_stamp_s": stamp_seconds(node.raw),
            "overlay_stamp_s": stamp_seconds(node.overlay),
            "projection_only_stamp_s": stamp_seconds(node.projection_only),
            "depth_stamp_s": stamp_seconds(node.depth),
            "mask_stamp_s": stamp_seconds(node.mask),
            "cloud_stamp_s": stamp_seconds(node.cloud),
            "raw_cloud_stamp_s": stamp_seconds(node.raw_cloud),
            "camera_info_stamp_s": stamp_seconds(node.info),
            "overlay_depth_delta_s": abs(
                stamp_seconds(node.overlay) - stamp_seconds(node.depth)
            ),
            "overlay_raw_delta_s": abs(
                stamp_seconds(node.overlay) - stamp_seconds(node.raw)
            ),
            "sparse_depth_finite": int(np.isfinite(depth).sum()),
            "sparse_depth_shape": list(depth.shape),
            "sparse_depth_min_m": (
                float(np.nanmin(depth)) if np.isfinite(depth).any() else None
            ),
            "sparse_depth_max_m": (
                float(np.nanmax(depth)) if np.isfinite(depth).any() else None
            ),
            "colored_point_count": int(len(raw_cloud)),
            "camera_visible_point_count": int(len(visible_points)),
            "raw_lidar_point_count": int(len(raw_xyz)),
            "stats": stats,
        }
        (args.output / "snapshot.json").write_text(
            json.dumps(record, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        print(json.dumps(record))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
