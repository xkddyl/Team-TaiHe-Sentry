#!/usr/bin/env python3
"""Capture one synchronized calibration image, LiDAR cloud and camera info."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2


ROOT = Path(__file__).resolve().parents[1]


def stamp_seconds(message):
    return float(message.header.stamp.sec) + (
        float(message.header.stamp.nanosec) * 1.0e-9
    )


def decode_image(message):
    channels = {
        "rgb8": 3,
        "bgr8": 3,
        "rgba8": 4,
        "bgra8": 4,
        "mono8": 1,
    }.get(message.encoding)
    if channels is None:
        raise RuntimeError(f"unsupported image encoding: {message.encoding}")
    data = np.frombuffer(bytes(message.data), dtype=np.uint8)
    image = data.reshape(message.height, message.width, channels)
    if message.encoding == "rgb8":
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    elif message.encoding == "rgba8":
        image = cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
    elif message.encoding == "bgra8":
        image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    elif channels == 1:
        image = np.repeat(image, 3, axis=2)
    return np.ascontiguousarray(image)


class SnapshotNode(Node):
    def __init__(self, minimum_stamp_s=0.0):
        super().__init__("opencalib_snapshot")
        self.minimum_stamp_s = float(minimum_stamp_s)
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=3,
        )
        image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.image = None
        self.camera_info = None
        self.cloud = None
        self.create_subscription(
            Image, "/sentry/camera/image_raw", self.on_image, image_qos
        )
        self.create_subscription(
            CameraInfo,
            "/sentry/camera/camera_info",
            self.on_camera_info,
            image_qos,
        )
        self.create_subscription(
            PointCloud2,
            "/sentry/lidar/points",
            self.on_cloud,
            sensor_qos,
        )

    def on_image(self, message):
        if stamp_seconds(message) <= self.minimum_stamp_s:
            return
        self.image = message

    def on_camera_info(self, message):
        self.camera_info = message

    def on_cloud(self, message):
        self.cloud = message


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "calibration/datasets/intrinsics/observability",
    )
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--min-stamp", type=float, default=0.0)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = SnapshotNode(args.min_stamp)
    try:
        deadline = node.get_clock().now().nanoseconds + int(
            args.timeout * 1.0e9
        )
        while rclpy.ok() and node.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
            if node.image and node.camera_info and node.cloud:
                break
        if node.image is None or node.camera_info is None or node.cloud is None:
            raise RuntimeError(
                "timed out waiting for image, CameraInfo and LiDAR cloud"
            )

        image = decode_image(node.image)
        cv2.imwrite(str(args.output / "raw.png"), image)

        points = point_cloud2.read_points_numpy(
            node.cloud, field_names=("x", "y", "z"), skip_nans=True
        )
        np.save(args.output / "lidar_xyz.npy", points)

        record = {
            "status": "V014_2_OPENCALIB_OBSERVABILITY_SNAPSHOT",
            "image": {
                "stamp_s": stamp_seconds(node.image),
                "frame_id": node.image.header.frame_id,
                "encoding": node.image.encoding,
                "width": node.image.width,
                "height": node.image.height,
                "min": int(image.min()),
                "max": int(image.max()),
                "mean": float(image.mean()),
                "std": float(image.std()),
                "nonuniform": bool(image.std() > 1.0),
            },
            "camera_info": {
                "stamp_s": stamp_seconds(node.camera_info),
                "frame_id": node.camera_info.header.frame_id,
                "width": node.camera_info.width,
                "height": node.camera_info.height,
                "k": list(node.camera_info.k),
                "d": list(node.camera_info.d),
                "distortion_model": node.camera_info.distortion_model,
            },
            "lidar": {
                "stamp_s": stamp_seconds(node.cloud),
                "frame_id": node.cloud.header.frame_id,
                "width": node.cloud.width,
                "height": node.cloud.height,
                "finite_points": int(len(points)),
                "fields": [
                    {"name": field.name, "datatype": field.datatype}
                    for field in node.cloud.fields
                ],
                "xyz_min": points.min(axis=0).tolist() if len(points) else None,
                "xyz_max": points.max(axis=0).tolist() if len(points) else None,
            },
            "image_lidar_delta_s": abs(
                stamp_seconds(node.image) - stamp_seconds(node.cloud)
            ),
            "image_camera_info_delta_s": abs(
                stamp_seconds(node.image) - stamp_seconds(node.camera_info)
            ),
        }
        (args.output / "capture.json").write_text(
            json.dumps(record, indent=2) + "\n", encoding="utf-8"
        )
        print(json.dumps(record, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
