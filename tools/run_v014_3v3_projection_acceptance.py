#!/usr/bin/env python3
"""Validate LiDAR-to-camera projection and colored cloud in the 3V3 field."""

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
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64, String


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/lidar_camera_projection"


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


def cloud_xyz(message):
    points = point_cloud2.read_points(
        message, field_names=("x", "y", "z"), skip_nans=True
    )
    rows = np.asarray(points)
    if rows.size == 0:
        return np.empty((0, 3), dtype=float)
    return np.column_stack(
        (
            np.asarray(rows["x"], dtype=float),
            np.asarray(rows["y"], dtype=float),
            np.asarray(rows["z"], dtype=float),
        )
    )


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
        "v014_3v3_projection_acceptance",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    best_effort = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=20,
    )
    reliable = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=20,
    )
    state = {
        "raw": [],
        "colored": [],
        "image": [],
        "overlay": [],
        "info": [],
        "stats": [],
        "joints": [],
        "status": [],
        "clock": [],
    }
    for message_type, topic, key, qos in (
        (PointCloud2, CONFIG["ros2"]["lidar_topic"], "raw", best_effort),
        (
            PointCloud2,
            CONFIG["ros2"]["colored_points_topic"],
            "colored",
            best_effort,
        ),
        (Image, CONFIG["ros2"]["image_topic"], "image", best_effort),
        (
            Image,
            "/sentry/fusion/lidar_projection/image",
            "overlay",
            best_effort,
        ),
        (
            CameraInfo,
            CONFIG["ros2"]["camera_info_topic"],
            "info",
            best_effort,
        ),
        (
            String,
            "/sentry/fusion/lidar_projection/stats",
            "stats",
            reliable,
        ),
        (
            JointState,
            CONFIG["ros2"]["joint_states_topic"],
            "joints",
            reliable,
        ),
        (
            String,
            CONFIG["ros2"]["control_status_topic"],
            "status",
            reliable,
        ),
    ):
        node.create_subscription(
            message_type,
            topic,
            lambda message, key=key: (
                state[key].append(message),
                state[key].__delitem__(slice(0, -60)),
            ),
            qos,
        )
    from rosgraph_msgs.msg import Clock

    node.create_subscription(
        Clock,
        CONFIG["ros2"]["clock_topic"],
        lambda message: (
            state["clock"].append(message),
            state["clock"].__delitem__(slice(0, -60)),
        ),
        best_effort,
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

    def publish_zero():
        command_publisher.publish(Twist())

    def sim_time():
        if not state["joints"]:
            return None
        stamp = state["joints"][-1].header.stamp
        return float(stamp.sec) + stamp.nanosec * 1.0e-9

    def spin_sim(seconds):
        start_sim = None
        deadline = time.monotonic() + max(120.0, seconds * 30.0)
        while time.monotonic() < deadline:
            publish_zero()
            rclpy.spin_once(node, timeout_sec=0.02)
            current = sim_time()
            if start_sim is None and current is not None:
                start_sim = current
            if start_sim is not None and current - start_sim >= seconds:
                return
        raise RuntimeError(f"simulation spin timed out after {seconds}s")

    def joint(name):
        if not state["joints"]:
            return None
        message = state["joints"][-1]
        try:
            return float(message.position[list(message.name).index(name)])
        except (ValueError, IndexError):
            return None

    def wait_joint(publisher, name, target, timeout=8.0):
        start_sim = None
        deadline = time.monotonic() + max(120.0, timeout * 30.0)
        while time.monotonic() < deadline:
            publisher.publish(Float64(data=float(target)))
            command_publisher.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.02)
            value = joint(name)
            if value is not None and abs(value - target) < 0.03:
                return value
            current = sim_time()
            if start_sim is None and current is not None:
                start_sim = current
            if start_sim is not None and current - start_sim >= timeout:
                break
        raise RuntimeError(f"{name} did not reach target {target}")

    deadline = time.monotonic() + 45.0
    required = ("raw", "colored", "image", "overlay", "info", "stats", "joints")
    while time.monotonic() < deadline:
        publish_zero()
        rclpy.spin_once(node, timeout_sec=0.05)
        if all(state[key] for key in required):
            break
    if not all(state[key] for key in required):
        raise RuntimeError("projection topics did not become live")
    discovery_deadline = time.monotonic() + 10.0
    while time.monotonic() < discovery_deadline:
        publish_zero()
        rclpy.spin_once(node, timeout_sec=0.02)
        if (
            yaw_publisher.get_subscription_count() >= 1
            and pitch_publisher.get_subscription_count() >= 1
        ):
            break
    if (
        yaw_publisher.get_subscription_count() < 1
        or pitch_publisher.get_subscription_count() < 1
    ):
        raise RuntimeError("gimbal command subscribers were not discovered")

    captures = []

    def capture(name):
        phase_start = sim_time()
        fresh_stats = None
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            publish_zero()
            rclpy.spin_once(node, timeout_sec=0.02)
            current_sim = sim_time()
            if not state["stats"]:
                continue
            candidate = json.loads(state["stats"][-1].data)
            if (
                phase_start is not None
                and current_sim is not None
                and current_sim - phase_start >= 0.2
                and candidate.get("cloud_stamp_s", -math.inf)
                > phase_start - 1.0e-6
            ):
                fresh_stats = candidate
                break
        if fresh_stats is None:
            raise RuntimeError(f"{name} projection frame did not refresh")
        spin_sim(0.2)
        overlay_message = state["overlay"][-1]
        overlay_stamp = (
            overlay_message.header.stamp.sec
            + overlay_message.header.stamp.nanosec * 1.0e-9
        )
        image_message = min(
            state["image"],
            key=lambda message: abs(
                message.header.stamp.sec
                + message.header.stamp.nanosec * 1.0e-9
                - overlay_stamp
            ),
        )
        raw = image_array(image_message)
        overlay = image_array(overlay_message)
        raw_path = OUTPUT / f"{name}_IMAGE.png"
        overlay_path = OUTPUT / f"{name}_PROJECTION.png"
        cv2.imwrite(str(raw_path), raw)
        cv2.imwrite(str(overlay_path), overlay)
        raw_for_difference = cv2.resize(
            raw,
            (overlay.shape[1], overlay.shape[0]),
            interpolation=cv2.INTER_AREA,
        )
        difference = cv2.absdiff(raw_for_difference, overlay)
        stats = fresh_stats
        raw_xyz = cloud_xyz(state["raw"][-1])
        colored_message = state["colored"][-1]
        colored_xyz = cloud_xyz(colored_message)
        colored_points = point_cloud2.read_points(
            colored_message,
            field_names=("rgb",),
            skip_nans=True,
        )
        packed_rgb = np.asarray(np.asarray(colored_points)["rgb"], dtype=np.float32)
        packed_uint = packed_rgb.view(np.uint32)
        nonblack = int(
            np.count_nonzero(
                ((packed_uint >> 16) & 0xFF)
                | ((packed_uint >> 8) & 0xFF)
                | (packed_uint & 0xFF)
            )
        )
        captures.append(
            {
                "name": name,
                "image": str(raw_path),
                "projection_image": str(overlay_path),
                "image_std": float(np.std(raw.astype(np.float32))),
                "overlay_std": float(np.std(overlay.astype(np.float32))),
                "overlay_mean_abs_difference": float(np.mean(difference)),
                "overlay_changed_pixels": int(
                    np.count_nonzero(np.any(difference > 0, axis=2))
                ),
                "colored_nonblack_points": nonblack,
                "yaw1_joint_rad": joint("yaw1_joint"),
                "pitch_joint_rad": joint("pitch_joint"),
                "raw_point_count": int(len(raw_xyz)),
                "colored_point_count": int(len(colored_xyz)),
                "stats": stats,
            }
        )

    wait_joint(yaw_publisher, "yaw1_joint", 0.0)
    wait_joint(pitch_publisher, "pitch_joint", 0.0)
    capture("A_FIELD_STATIC")
    wait_joint(yaw_publisher, "yaw1_joint", math.radians(30.0))
    capture("B_YAW_PLUS_30")
    wait_joint(yaw_publisher, "yaw1_joint", math.radians(-30.0))
    capture("C_YAW_MINUS_30")
    wait_joint(yaw_publisher, "yaw1_joint", 0.0)
    wait_joint(pitch_publisher, "pitch_joint", math.radians(5.0))
    capture("D_PITCH_PLUS_5")
    wait_joint(pitch_publisher, "pitch_joint", math.radians(-5.0))
    capture("E_PITCH_MINUS_5")
    wait_joint(pitch_publisher, "pitch_joint", math.radians(5.0))
    wait_joint(yaw_publisher, "yaw1_joint", math.radians(20.0))
    capture("F_YAW_PITCH_COMBINED")

    wait_joint(yaw_publisher, "yaw1_joint", 0.0)
    wait_joint(pitch_publisher, "pitch_joint", 0.0)
    start_sim = None
    motion = Twist()
    motion.linear.x = 0.1
    deadline = time.monotonic() + 120.0
    while time.monotonic() < deadline:
        command_publisher.publish(motion)
        rclpy.spin_once(node, timeout_sec=0.02)
        current = sim_time()
        if start_sim is None and current is not None:
            start_sim = current
        if start_sim is not None and current - start_sim >= 2.0:
            break
    publish_zero()
    spin_sim(0.6)
    capture("G_CHASSIS_MOTION")

    checks = {
        "all_camera_images_nonblank": all(
            row["image_std"] > 8.0 for row in captures
        ),
        "all_projection_images_nonblank": all(
            row["overlay_std"] > 8.0 for row in captures
        ),
        "all_projection_images_contain_lidar_pixels": all(
            row["overlay_changed_pixels"] > 0 for row in captures
        ),
        "raw_lidar_nonempty": all(
            row["raw_point_count"] > 1000 for row in captures
        ),
        "colored_cloud_nonempty": all(
            row["colored_point_count"] > 1000 for row in captures
        ),
        "colored_cloud_has_nonblack_rgb": all(
            row["colored_nonblack_points"] > 0 for row in captures
        ),
        "visible_projection_points": all(
            row["stats"].get("visible_colored_points", 0) > 0
            for row in captures
        ),
        "synchronized_samples": all(
            row["stats"].get("image_delta_s", math.inf) <= 0.12
            and row["stats"].get("camera_info_delta_s", math.inf) <= 0.12
            for row in captures
        ),
        "tf_failures_low": (
            captures[-1]["stats"].get("tf_failures", 0)
            <= max(1, captures[-1]["stats"].get("clouds_received", 1) // 20)
        ),
        "yaw_plus_motion": abs(
            captures[1]["yaw1_joint_rad"] - math.radians(30.0)
        )
        < 0.05,
        "yaw_minus_motion": abs(
            captures[2]["yaw1_joint_rad"] + math.radians(30.0)
        )
        < 0.05,
        "pitch_plus_motion": abs(
            captures[3]["pitch_joint_rad"] - math.radians(5.0)
        )
        < 0.05,
        "pitch_minus_motion": abs(
            captures[4]["pitch_joint_rad"] + math.radians(5.0)
        )
        < 0.05,
        "combined_gimbal_motion": (
            abs(captures[5]["yaw1_joint_rad"] - math.radians(20.0)) < 0.05
            and abs(captures[5]["pitch_joint_rad"] - math.radians(5.0)) < 0.05
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-PROJECTION-001",
        "status": (
            "V014_2_LIDAR_CAMERA_PROJECTION_PASS"
            if all(checks.values())
            else "V014_2_LIDAR_CAMERA_PROJECTION_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "scene": CONFIG["scene"],
        "scene_sha256": CONFIG["scene_sha256"],
        "camera_info": {
            "width": state["info"][-1].width,
            "height": state["info"][-1].height,
            "frame_id": state["info"][-1].header.frame_id,
            "k": list(state["info"][-1].k),
            "d": list(state["info"][-1].d),
            "p": list(state["info"][-1].p),
        },
        "captures": captures,
        "checks": checks,
        "projection_method": (
            "Timestamp-matched RTX LiDAR PointCloud2, per-sample tf2 lookup "
            "from mid360_link to camera_optical_frame, ideal pinhole projection, "
            "bounded 2-pixel LiDAR depth Z-buffer."
        ),
        "limitations": [
            "The extrinsic is simulation installation truth, not a measured hardware calibration.",
            "The RTX LiDAR is a rotary engineering surrogate and does not reproduce Livox non-repetitive scanning.",
            "Per-point timestamps are unavailable; only frame-level temporal alignment is validated.",
            "Occlusion uses a LiDAR projection Z-buffer, not a calibrated RGB-D visibility test.",
        ],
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
