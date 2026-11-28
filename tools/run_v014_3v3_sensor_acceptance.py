#!/usr/bin/env python3
"""Validate camera, MID-360 surrogate, IMU, TF and fusion on the field."""

from __future__ import annotations

import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/v014_3v3_sensors"


def image_array(message):
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}[message.encoding]
    image = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(
        message.height, message.width, channels
    )
    if channels == 4:
        image = image[..., :3]
    if message.encoding == "rgb8":
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return image


def cloud_summary(message):
    points = list(
        point_cloud2.read_points(
            message, field_names=("x", "y", "z"), skip_nans=True
        )
    )
    if not points:
        return {"count": 0}
    rows = np.asarray(points)
    xyz = np.column_stack(
        (
            np.asarray(rows["x"], dtype=float),
            np.asarray(rows["y"], dtype=float),
            np.asarray(rows["z"], dtype=float),
        )
    )
    ranges = np.linalg.norm(xyz, axis=1)
    valid = np.isfinite(ranges) & (ranges >= 0.09) & (ranges <= 40.0)
    valid_ranges = ranges[valid]
    if valid_ranges.size == 0:
        return {
            "count": int(len(xyz)),
            "valid_count": 0,
            "invalid_count": int(len(xyz)),
            "frame_id": message.header.frame_id,
            "stamp_s": float(message.header.stamp.sec)
            + message.header.stamp.nanosec * 1.0e-9,
        }
    return {
        "count": int(len(xyz)),
        "valid_count": int(valid_ranges.size),
        "invalid_count": int(len(xyz) - valid_ranges.size),
        "range_min_m": float(valid_ranges.min()),
        "range_median_m": float(np.median(valid_ranges)),
        "range_max_m": float(valid_ranges.max()),
        "frame_id": message.header.frame_id,
        "stamp_s": float(message.header.stamp.sec)
        + message.header.stamp.nanosec * 1.0e-9,
    }


def colored_cloud_summary(message):
    points = list(
        point_cloud2.read_points(
            message,
            field_names=("x", "y", "z", "rgb"),
            skip_nans=True,
        )
    )
    nonblack = 0
    rows = np.asarray(points)
    packed_values = np.asarray(rows["rgb"])
    for value in packed_values:
        packed = int(np.asarray(value, dtype=np.float32).view(np.uint32))
        if (
            (packed >> 16) & 0xFF
            or (packed >> 8) & 0xFF
            or packed & 0xFF
        ):
            nonblack += 1
    return {
        "count": int(len(points)),
        "nonblack_points": int(nonblack),
        "frame_id": message.header.frame_id,
    }


def json_safe(value):
    if isinstance(value, dict):
        return {str(key): json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    if isinstance(value, np.bool_):
        return bool(value)
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=None)
    node = rclpy.create_node(
        "v014_3v3_sensor_acceptance",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    state = {
        "images": [],
        "camera_info": [],
        "lidar": [],
        "colored": [],
        "imu": [],
        "clock": [],
        "joints": [],
        "tf": [],
        "tf_static": [],
        "status": [],
    }
    best_effort = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=30,
    )
    reliable = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=30,
    )
    static = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=30,
    )
    subscribers = (
        (Image, CONFIG["ros2"]["image_topic"], "images", best_effort),
        (
            CameraInfo,
            CONFIG["ros2"]["camera_info_topic"],
            "camera_info",
            best_effort,
        ),
        (PointCloud2, CONFIG["ros2"]["lidar_topic"], "lidar", best_effort),
        (
            PointCloud2,
            CONFIG["ros2"]["colored_points_topic"],
            "colored",
            reliable,
        ),
        (Imu, CONFIG["ros2"]["imu_topic"], "imu", best_effort),
        (Clock, CONFIG["ros2"]["clock_topic"], "clock", best_effort),
        (
            JointState,
            CONFIG["ros2"]["joint_states_topic"],
            "joints",
            reliable,
        ),
        (TFMessage, CONFIG["ros2"]["tf_topic"], "tf", reliable),
        (
            TFMessage,
            CONFIG["ros2"]["tf_static_topic"],
            "tf_static",
            static,
        ),
        (
            String,
            CONFIG["ros2"]["control_status_topic"],
            "status",
            reliable,
        ),
    )
    for message_type, topic, key, qos in subscribers:
        node.create_subscription(
            message_type,
            topic,
            lambda message, key=key: (
                state[key].append(message),
                state[key].__delitem__(slice(0, -100)),
            ),
            qos,
        )
    yaw_publisher = node.create_publisher(
        Float64, CONFIG["control"]["gimbal_yaw_command_topic"], reliable
    )
    pitch_publisher = node.create_publisher(
        Float64, CONFIG["control"]["gimbal_pitch_command_topic"], reliable
    )
    command_publisher = node.create_publisher(
        Twist, CONFIG["control"]["command_topic"], reliable
    )

    def spin(duration):
        deadline = time.monotonic() + duration
        zero = Twist()
        while time.monotonic() < deadline:
            command_publisher.publish(zero)
            rclpy.spin_once(node, timeout_sec=0.02)

    def latest_joint(name):
        if not state["joints"]:
            return None
        message = state["joints"][-1]
        try:
            return float(message.position[list(message.name).index(name)])
        except (ValueError, IndexError):
            return None

    def move_joint(topic_publisher, joint_name, target, timeout=20.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            topic_publisher.publish(Float64(data=float(target)))
            command_publisher.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.02)
            actual = latest_joint(joint_name)
            if actual is not None and abs(actual - target) < 0.025:
                return actual
        raise RuntimeError(f"{joint_name} did not reach {target}")

    deadline = time.monotonic() + 45.0
    while time.monotonic() < deadline:
        ready = all(
            state[key]
            for key in (
                "images",
                "camera_info",
                "lidar",
                "colored",
                "imu",
                "clock",
                "joints",
                "tf",
                "tf_static",
            )
        )
        if ready:
            break
        command_publisher.publish(Twist())
        rclpy.spin_once(node, timeout_sec=0.05)
    if not all(
        state[key]
        for key in (
            "images",
            "camera_info",
            "lidar",
            "colored",
            "imu",
            "clock",
            "joints",
            "tf",
            "tf_static",
        )
    ):
        raise RuntimeError("required sensor topics did not become live")

    captures = []

    def capture(name):
        spin(0.6)
        image_message = state["images"][-1]
        image = image_array(image_message)
        path = OUTPUT / f"{name}.png"
        cv2.imwrite(str(path), image)
        captures.append(
            {
                "name": name,
                "image": str(path),
                "yaw1_joint_rad": latest_joint("yaw1_joint"),
                "pitch_joint_rad": latest_joint("pitch_joint"),
                "image_mean": float(np.mean(image.astype(np.float32))),
                "image_std": float(np.std(image.astype(np.float32))),
                "raw_cloud": cloud_summary(state["lidar"][-1]),
                "colored_cloud": colored_cloud_summary(state["colored"][-1]),
            }
        )

    move_joint(yaw_publisher, "yaw1_joint", 0.0)
    move_joint(pitch_publisher, "pitch_joint", 0.0)
    capture("A_FIELD_STATIC")
    move_joint(yaw_publisher, "yaw1_joint", math.radians(30.0))
    capture("B_YAW_PLUS_30")
    move_joint(yaw_publisher, "yaw1_joint", 0.0)
    capture("C_YAW_ZERO")
    move_joint(yaw_publisher, "yaw1_joint", math.radians(-30.0))
    capture("D_YAW_MINUS_30")
    move_joint(yaw_publisher, "yaw1_joint", 0.0)
    move_joint(pitch_publisher, "pitch_joint", math.radians(5.0))
    capture("E_PITCH_PLUS_5")
    move_joint(pitch_publisher, "pitch_joint", math.radians(-5.0))
    capture("F_PITCH_MINUS_5")
    move_joint(pitch_publisher, "pitch_joint", 0.0)

    tf_pairs = {
        (transform.header.frame_id, transform.child_frame_id)
        for key in ("tf", "tf_static")
        for message in state[key]
        for transform in message.transforms
    }
    camera_info = state["camera_info"][-1]
    last_imu = state["imu"][-1]
    last_clock = state["clock"][-1].clock
    clock_s = float(last_clock.sec) + last_clock.nanosec * 1.0e-9
    raw_clouds = [cloud_summary(message) for message in state["lidar"][-20:]]
    colored_clouds = [
        colored_cloud_summary(message) for message in state["colored"][-20:]
    ]
    static_difference = []
    base_image = cv2.imread(captures[0]["image"]).astype(np.int16)
    for capture_row in captures[1:]:
        image = cv2.imread(capture_row["image"]).astype(np.int16)
        static_difference.append(
            float(np.mean(np.abs(image - base_image)))
        )
    checks = {
        "camera_images_nonblank": all(
            row["image_std"] > 8.0 for row in captures
        ),
        "camera_info_valid": (
            camera_info.width > 0
            and camera_info.height > 0
            and camera_info.k[0] > 0.0
            and camera_info.p[0] > 0.0
        ),
        "camera_resolution_expected": (
            camera_info.width == 1440 and camera_info.height == 1080
        ),
        "yaw_changes_camera_image": (
            static_difference[0] > 1.0 and static_difference[2] > 1.0
        ),
        "pitch_changes_camera_image": (
            static_difference[3] > 0.3 and static_difference[4] > 0.3
        ),
        "lidar_nonempty_continuously": (
            len(raw_clouds) >= 5
            and all(row.get("valid_count", 0) > 1000 for row in raw_clouds)
        ),
        "lidar_field_ranges_plausible": all(
            0.09 <= row["range_min_m"] <= row["range_max_m"] <= 40.0
            for row in raw_clouds
        ),
        "colored_cloud_has_camera_colors": (
            len(colored_clouds) >= 5
            and all(row["count"] > 0 for row in colored_clouds)
            and any(row["nonblack_points"] > 0 for row in colored_clouds)
        ),
        "imu_numeric": all(
            math.isfinite(value)
            for value in (
                last_imu.linear_acceleration.x,
                last_imu.linear_acceleration.y,
                last_imu.linear_acceleration.z,
                last_imu.angular_velocity.x,
                last_imu.angular_velocity.y,
                last_imu.angular_velocity.z,
            )
        ),
        "tf_tree_complete": (
            ("world", "odom") in tf_pairs
            and ("world", "base_link") in tf_pairs
            and ("pitch_Link", "camera_link") in tf_pairs
            and ("yaw1_Link", "mid360_link") in tf_pairs
            and ("mid360_link", "imu_link") in tf_pairs
        ),
        "simulation_time_aligned": abs(
            clock_s
            - (
                last_imu.header.stamp.sec
                + last_imu.header.stamp.nanosec * 1.0e-9
            )
        )
        < 0.5,
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-SENSOR-001",
        "status": (
            "V014_2_FIELD_SENSOR_PASS"
            if all(checks.values())
            else "V014_2_FIELD_SENSOR_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "scene": CONFIG["scene"],
        "scene_sha256": CONFIG["scene_sha256"],
        "message_counts": {key: len(value) for key, value in state.items()},
        "captures": captures,
        "raw_clouds": raw_clouds,
        "colored_clouds": colored_clouds,
        "tf_pairs": [
            {"parent": parent, "child": child}
            for parent, child in sorted(tf_pairs)
        ],
        "camera_info": {
            "width": camera_info.width,
            "height": camera_info.height,
            "frame_id": camera_info.header.frame_id,
            "k": list(camera_info.k),
            "p": list(camera_info.p),
        },
        "last_imu": {
            "frame_id": last_imu.header.frame_id,
            "stamp_s": float(last_imu.header.stamp.sec)
            + last_imu.header.stamp.nanosec * 1.0e-9,
            "linear_acceleration_m_s2": [
                last_imu.linear_acceleration.x,
                last_imu.linear_acceleration.y,
                last_imu.linear_acceleration.z,
            ],
            "angular_velocity_rad_s": [
                last_imu.angular_velocity.x,
                last_imu.angular_velocity.y,
                last_imu.angular_velocity.z,
            ],
        },
        "last_clock_s": clock_s,
        "checks": checks,
        "scope": (
            "Real RTX camera, RTX LiDAR surrogate, PhysX IMU, ROS 2 TF and "
            "camera-colored PointCloud2 on the RMUL 2027 3V3 field. "
            "Non-repetitive Livox trajectory is not claimed."
        ),
    }
    result = json_safe(result)
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    node.destroy_node()
    rclpy.shutdown()
    print(json.dumps(result))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
