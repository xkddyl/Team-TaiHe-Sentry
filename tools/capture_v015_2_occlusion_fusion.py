#!/usr/bin/env python3
"""Capture fusion outputs and timestamped camera-from-LiDAR transform."""

from __future__ import annotations

import json
import os
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import cv2
import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer


ROOT = Path(__file__).resolve().parents[1]
VARIANT_FILE = ROOT / "runs/occlusion_independent/VARIANT.json"
VARIANT = (
    json.loads(VARIANT_FILE.read_text(encoding="utf-8"))
    if VARIANT_FILE.is_file()
    else {}
)
OUTPUT = Path(
    os.environ.get(
        "SENTRY_OCCLUSION_ROOT",
        (
            VARIANT_FILE.parent / VARIANT.get("output_subdir", ".")
            if VARIANT
            else ROOT / "runs/occlusion"
        ),
    )
).resolve() / "measurement"
CALIBRATION = ROOT / "config/lidar_camera_extrinsics_opencalib_sim.yaml"


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def matrix_from_transform(message):
    t = message.transform.translation
    q = message.transform.rotation
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    matrix[:3, 3] = [float(t.x), float(t.y), float(t.z)]
    return matrix


def inverse(matrix):
    output = np.eye(4)
    output[:3, :3] = matrix[:3, :3].T
    output[:3, 3] = -output[:3, :3] @ matrix[:3, 3]
    return output


class OcclusionCapture(Node):
    def __init__(self):
        super().__init__("v015_2_occlusion_capture")
        best = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=3,
        )
        reliable = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=50,
        )
        self.buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.raw = None
        self.camera_info = None
        self.colored = None
        self.visible = None
        self.stats = None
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
        for message_type, topic, key in (
            (Image, "/sentry/camera/image_raw", "raw"),
            (CameraInfo, "/sentry/camera/camera_info", "camera_info"),
            (
                PointCloud2,
                "/sentry/fusion/colored_points",
                "colored",
            ),
            (
                PointCloud2,
                "/sentry/fusion/camera_visible_points",
                "visible",
            ),
        ):
            self.create_subscription(
                message_type,
                topic,
                lambda message, name=key: setattr(self, name, message),
                best,
            )
        self.create_subscription(
            String,
            "/sentry/fusion/lidar_projection/stats",
            lambda message: setattr(
                self, "stats", json.loads(message.data)
            ),
            reliable,
        )

    def on_tf(self, message):
        for transform in message.transforms:
            self.buffer.set_transform(transform, "v015_2_occlusion_capture")

    def on_tf_static(self, message):
        for transform in message.transforms:
            self.buffer.set_transform_static(
                transform, "v015_2_occlusion_capture_static"
            )


def read_xyz(message):
    return point_cloud2.read_points_numpy(
        message, field_names=("x", "y", "z"), skip_nans=True
    ).astype(np.float64)


def read_visibility_state(message):
    names = {field.name for field in message.fields}
    if "visibility_state" not in names:
        return None
    records = point_cloud2.read_points(
        message,
        field_names=("visibility_state",),
        skip_nans=False,
    )
    values = []
    for record in records:
        values.append(
            record["visibility_state"]
            if isinstance(record, np.void)
            else record[0]
        )
    return np.asarray(values, dtype=np.uint8)


def save_image(path, message):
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
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    cv2.imwrite(str(path), image)


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = OcclusionCapture()
    deadline = time.monotonic() + 90.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if all(
            getattr(node, key) is not None
            for key in ("raw", "camera_info", "colored", "visible", "stats")
        ):
            raw_stamp = stamp_seconds(node.raw.header.stamp)
            colored_stamp = stamp_seconds(node.colored.header.stamp)
            visible_stamp = stamp_seconds(node.visible.header.stamp)
            stats_stamp = node.stats.get("cloud_stamp_s")
            if (
                abs(raw_stamp - colored_stamp) <= 0.21
                and abs(colored_stamp - visible_stamp) <= 1.0e-9
                and stats_stamp is not None
                and abs(float(stats_stamp) - colored_stamp) <= 1.0e-9
            ):
                break
    else:
        raise RuntimeError("occlusion fusion capture timed out")
    assert node.raw is not None
    assert node.camera_info is not None
    assert node.colored is not None
    assert node.visible is not None
    assert node.stats is not None
    image_stamp = Time.from_msg(node.raw.header.stamp)
    cloud_stamp = Time.from_msg(node.colored.header.stamp)
    odom_from_camera = matrix_from_transform(
        node.buffer.lookup_transform(
            "odom",
            "camera_optical_frame",
            image_stamp,
            timeout=Duration(seconds=0.3),
        )
    )
    odom_from_lidar = matrix_from_transform(
        node.buffer.lookup_transform(
            "odom",
            "mid360_link",
            cloud_stamp,
            timeout=Duration(seconds=0.3),
        )
    )
    calibration = yaml.safe_load(
        CALIBRATION.read_text(encoding="utf-8")
    )
    calibrated = np.asarray(
        calibration["matrix_column_vector_t_camera_from_lidar"],
        dtype=np.float64,
    )
    authored_path = ROOT / "config/lidar_camera_extrinsics_sim.yaml"
    authored = np.asarray(
        yaml.safe_load(
            authored_path.read_text(encoding="utf-8")
        )["matrix_column_vector_t_camera_from_lidar"],
        dtype=np.float64,
    )
    extrinsic_correction = calibrated @ inverse(authored)
    camera_from_lidar = (
        extrinsic_correction
        @ inverse(odom_from_camera)
        @ odom_from_lidar
    )
    raw = read_xyz(node.colored)
    visible = read_xyz(node.visible)
    visibility_state = read_visibility_state(node.colored)
    np.save(OUTPUT / "colored_xyz.npy", raw)
    np.save(OUTPUT / "visible_xyz.npy", visible)
    if visibility_state is not None:
        np.save(OUTPUT / "visibility_state.npy", visibility_state)
    np.save(OUTPUT / "camera_from_lidar.npy", camera_from_lidar)
    save_image(OUTPUT / "raw.png", node.raw)
    info = node.camera_info
    payload = {
        "schema": "S-ROS-FUSION-01-V015-3-OCCLUSION-CAPTURE-001",
        "status": "V015_2_OCCLUSION_CAPTURE_PASS",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "image_stamp_s": stamp_seconds(node.raw.header.stamp),
        "cloud_stamp_s": stamp_seconds(node.colored.header.stamp),
        "visible_cloud_stamp_s": stamp_seconds(
            node.visible.header.stamp
        ),
        "image_lidar_delta_s": abs(
            stamp_seconds(node.raw.header.stamp)
            - stamp_seconds(node.colored.header.stamp)
        ),
        "camera_info": {
            "width": int(info.width),
            "height": int(info.height),
            "k": [float(value) for value in info.k],
            "d": [float(value) for value in info.d],
            "frame_id": info.header.frame_id,
        },
        "camera_from_lidar": camera_from_lidar.tolist(),
        "extrinsic_correction": extrinsic_correction.tolist(),
        "colored_xyz_count": len(raw),
        "visible_xyz_count": len(visible),
        "visibility_state_counts": (
            {
                "UNKNOWN": int((visibility_state == 0).sum()),
                "VISIBLE": int((visibility_state == 1).sum()),
                "OCCLUDED": int((visibility_state == 2).sum()),
            }
            if visibility_state is not None
            else None
        ),
        "fusion_stats": node.stats,
        "evaluation_note": (
            "The camera depth annotator is independent; projection here is "
            "used only to compare visibility labels, not to generate truth."
        ),
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps({
        key: payload[key]
        for key in (
            "status",
            "image_stamp_s",
            "cloud_stamp_s",
            "image_lidar_delta_s",
            "colored_xyz_count",
            "visible_xyz_count",
        )
    }))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
