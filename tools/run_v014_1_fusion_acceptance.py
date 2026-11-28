#!/usr/bin/env python3
"""Run V014.1 LiDAR-camera fusion while the chassis moves at 0.5 m/s."""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage


ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/v014_1_fusion/high_speed"


def stamp(message) -> float:
    return (
        float(message.header.stamp.sec)
        + float(message.header.stamp.nanosec) * 1.0e-9
    )


def sim_rate(samples: list[tuple[float, float]]) -> float:
    if len(samples) < 2:
        return 0.0
    sim_span = samples[-1][0] - samples[0][0]
    return (len(samples) - 1) / sim_span if sim_span > 0 else 0.0


def wall_rate(samples: list[tuple[float, float]]) -> float:
    if len(samples) < 2:
        return 0.0
    wall_span = samples[-1][1] - samples[0][1]
    return (len(samples) - 1) / wall_span if wall_span > 0 else 0.0


def image_array(message) -> np.ndarray:
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}[
        message.encoding
    ]
    image = np.frombuffer(message.data, dtype=np.uint8).reshape(
        message.height, message.width, channels
    )
    if channels == 4:
        image = image[..., :3]
    if message.encoding == "rgb8":
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return image


def cloud_xyz(message: PointCloud2) -> np.ndarray:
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


def run_gui_script(name: str, timeout: float = 45.0) -> None:
    completed = subprocess.run(
        [
            sys.executable,
            str(ROOT / "tools/gui_link.py"),
            "run-file",
            "--file",
            str(ROOT / "tools" / name),
            "--allow-remote-exec",
            "--timeout",
            str(timeout),
        ],
        cwd=ROOT,
        text=True,
        capture_output=True,
        timeout=timeout + 15.0,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"{name} failed:\n{completed.stdout}\n{completed.stderr}"
        )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--speed", type=float, default=0.5)
    parser.add_argument("--run-seconds", type=float, default=3.0)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = rclpy.create_node(
        "v014_1_fusion_acceptance",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    sensor_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=20,
    )
    reliable_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=30,
    )
    static_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=30,
    )
    streams = {
        key: []
        for key in (
            "image",
            "camera_info",
            "lidar",
            "imu",
            "colored",
            "projection",
            "stats",
            "truth",
            "odom",
            "tf",
            "tf_static",
            "status",
        )
    }
    message_counts = {key: 0 for key in streams}

    def add(key, message):
        message_counts[key] += 1
        try:
            if key in ("tf", "tf_static") and message.transforms:
                s = stamp(message.transforms[0])
            else:
                s = stamp(message)
        except AttributeError:
            if key == "stats" and isinstance(message, String):
                try:
                    s = float(json.loads(message.data).get("cloud_stamp_s", 0.0))
                except json.JSONDecodeError:
                    s = 0.0
            else:
                s = 0.0
        streams[key].append((s, time.monotonic(), message))
        if len(streams[key]) > 300:
            del streams[key][:-300]

    subscriptions = (
        (Image, CONFIG["ros2"]["image_topic"], "image", sensor_qos),
        (
            CameraInfo,
            CONFIG["ros2"]["camera_info_topic"],
            "camera_info",
            sensor_qos,
        ),
        (PointCloud2, CONFIG["ros2"]["lidar_topic"], "lidar", sensor_qos),
        (Imu, CONFIG["ros2"]["imu_topic"], "imu", sensor_qos),
        (
            PointCloud2,
            CONFIG["ros2"]["colored_points_topic"],
            "colored",
            reliable_qos,
        ),
        (
            Image,
            "/sentry/fusion/lidar_projection/image",
            "projection",
            reliable_qos,
        ),
        (
            String,
            "/sentry/fusion/lidar_projection/stats",
            "stats",
            reliable_qos,
        ),
        (
            Odometry,
            CONFIG["ros2"]["ground_truth_odom_topic"],
            "truth",
            reliable_qos,
        ),
        (Odometry, CONFIG["ros2"]["wheel_odom_topic"], "odom", reliable_qos),
        (TFMessage, "/tf", "tf", reliable_qos),
        (TFMessage, "/tf_static", "tf_static", static_qos),
        (String, CONFIG["ros2"]["control_status_topic"], "status", reliable_qos),
    )
    for message_type, topic, key, qos in subscriptions:
        node.create_subscription(
            message_type,
            topic,
            lambda message, key=key: add(key, message),
            qos,
        )
    command_publisher = node.create_publisher(
        Twist, CONFIG["control"]["command_topic"], 30
    )
    yaw_publisher = node.create_publisher(
        Float64, CONFIG["control"]["gimbal_yaw_command_topic"], 10
    )
    pitch_publisher = node.create_publisher(
        Float64, CONFIG["control"]["gimbal_pitch_command_topic"], 10
    )

    def publish_velocity(vx):
        message = Twist()
        message.linear.x = float(vx)
        command_publisher.publish(message)

    def spin_for(seconds, vx=0.0):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            publish_velocity(vx)
            rclpy.spin_once(node, timeout_sec=0.01)

    old_stamp = (
        stream_stamp(streams["truth"][-1][2])
        if streams["truth"]
        else -1.0
    )
    run_gui_script("stop_v014_timeline.py")
    time.sleep(2.0)
    run_gui_script("play_v014_timeline.py")
    deadline = time.monotonic() + 35.0
    while time.monotonic() < deadline:
        publish_velocity(0.0)
        rclpy.spin_once(node, timeout_sec=0.05)
        if (
            streams["truth"]
            and (
                stream_stamp(streams["truth"][-1][2]) < old_stamp - 0.25
                or (
                    old_stamp < 1.0
                    and stream_stamp(streams["truth"][-1][2]) > 0.25
                )
            )
            and streams["stats"]
            and streams["projection"]
        ):
            break
    if not streams["stats"]:
        raise RuntimeError("fusion did not start after Play")

    # Wait for the target command to be accepted and all steering modules to
    # reach the command-specific headings before starting the measurement.
    align_start = stream_stamp(streams["truth"][-1][2])
    align_deadline = time.monotonic() + 90.0
    while time.monotonic() < align_deadline:
        publish_velocity(args.speed)
        rclpy.spin_once(node, timeout_sec=0.02)
        status_rows = streams["status"]
        if status_rows:
            status = json.loads(status_rows[-1][2].data)
            if (
                bool(status.get("alignment_ready", False))
                and any(
                    abs(float(value)) > 1.0e-4
                    for value in status.get("wheel_target_rad_s", {}).values()
                )
            ):
                break
        if stream_stamp(streams["truth"][-1][2]) - align_start >= 15.0:
            raise RuntimeError("high-speed steering did not align")
    else:
        raise RuntimeError("timed out waiting for high-speed alignment")
    start_truth = streams["truth"][-1][2]
    start_stamp = stream_stamp(start_truth)
    start_position = np.array(
        [
            start_truth.pose.pose.position.x,
            start_truth.pose.pose.position.y,
            start_truth.pose.pose.position.z,
        ]
    )
    stats_before = json.loads(streams["stats"][-1][2].data)
    start_wall = time.monotonic()
    next_capture = start_stamp
    captures = []
    capture_index = 0
    while time.monotonic() < start_wall + args.run_seconds * 5.0 + 8.0:
        publish_velocity(args.speed)
        rclpy.spin_once(node, timeout_sec=0.01)
        current = streams["truth"][-1][2]
        current_stamp = stream_stamp(current)
        if current_stamp - start_stamp >= args.run_seconds:
            break
        if current_stamp >= next_capture and streams["stats"]:
            row = json.loads(streams["stats"][-1][2].data)
            if row.get("cloud_stamp_s", 0.0) >= next_capture:
                image_message = streams["image"][-1][2]
                projection_message = streams["projection"][-1][2]
                image = image_array(image_message)
                overlay = image_array(projection_message)
                diff = cv2.absdiff(image, overlay)
                name = f"HIGH_SPEED_{capture_index:02d}"
                image_path = OUTPUT / f"{name}_IMAGE.png"
                projection_path = OUTPUT / f"{name}_PROJECTION.png"
                cv2.imwrite(str(image_path), image)
                cv2.imwrite(str(projection_path), overlay)
                captures.append(
                    {
                        "name": name,
                        "image": str(image_path),
                        "projection_image": str(projection_path),
                        "changed_pixels": int(
                            np.count_nonzero(np.any(diff > 0, axis=2))
                        ),
                        "stats": row,
                    }
                )
                capture_index += 1
                next_capture = current_stamp + 0.45
    stop_position = np.array(
        [
            streams["truth"][-1][2].pose.pose.position.x,
            streams["truth"][-1][2].pose.pose.position.y,
            streams["truth"][-1][2].pose.pose.position.z,
        ]
    )
    stop_stamp = stream_stamp(streams["truth"][-1][2])
    simulation_span = stop_stamp - start_stamp
    publish_velocity(0.0)
    for _ in range(20):
        publish_velocity(0.0)
        rclpy.spin_once(node, timeout_sec=0.02)

    def selected(key):
        return [
            (item[0], item[1])
            for item in streams[key]
            if item[1] >= start_wall
        ]

    samples = {
        key: selected(key)
        for key in ("image", "lidar", "colored", "projection", "stats", "tf")
    }
    deltas = [
        float(row["stats"].get("image_delta_s", math.inf))
        for row in captures
    ]
    visible = [
        int(row["stats"].get("visible_colored_points", 0)) for row in captures
    ]
    inside = [
        int(row["stats"].get("points_inside_image", 0)) for row in captures
    ]
    end_to_end_speed = (
        float(np.linalg.norm(stop_position[:2] - start_position[:2]))
        / simulation_span
        if simulation_span > 0
        else 0.0
    )
    truth_samples = [
        item
        for item in streams["truth"]
        if item[1] >= start_wall and item[0] <= stop_stamp + 1.0e-6
    ]
    truth_positions = np.asarray(
        [
            [
                item[2].pose.pose.position.x,
                item[2].pose.pose.position.y,
            ]
            for item in truth_samples
        ]
    )
    truth_times = np.asarray([item[0] for item in truth_samples])
    relative_times = truth_times - truth_times[0] if truth_times.size else []
    truth_speeds = np.zeros(max(len(truth_samples) - 1, 0), dtype=float)
    truth_speed_unique = np.zeros(max(len(truth_samples) - 1, 0), dtype=bool)
    for index in range(1, len(truth_samples)):
        dt = truth_times[index] - truth_times[index - 1]
        if dt > 1.0e-5:
            truth_speeds[index - 1] = (
                np.linalg.norm(
                    truth_positions[index] - truth_positions[index - 1]
                )
                / dt
            )
            truth_speed_unique[index - 1] = True
    steady_mask = np.asarray(relative_times[1:]) >= 1.25
    steady_indices = np.flatnonzero(steady_mask & truth_speed_unique)
    if steady_indices.size >= 2:
        first_index = int(steady_indices[0])
        last_index = int(steady_indices[-1]) + 1
        steady_dt = truth_times[last_index] - truth_times[first_index]
        steady_speed = (
            float(
                np.linalg.norm(
                    truth_positions[last_index]
                    - truth_positions[first_index]
                )
                / steady_dt
            )
            if steady_dt > 1.0e-6
            else end_to_end_speed
        )
    else:
        steady_speed = end_to_end_speed
    rate_map = {
        key: {
            "simulation_hz": sim_rate(value),
            "wall_hz": wall_rate(value),
            "samples": len(value),
        }
        for key, value in samples.items()
    }
    quality_pass = (
        steady_speed >= 0.45
        and bool(captures)
        and all(np.isfinite(deltas))
        and max(deltas) <= 0.12
        and sum(visible) > 0
    )
    rate_target_pass = (
        rate_map["colored"]["wall_hz"] >= 5.0
        and rate_map["projection"]["wall_hz"] >= 5.0
    )
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-HIGH-SPEED-FUSION-001",
        "status": (
            "V014_2_HIGH_SPEED_FUSION_PASS"
            if quality_pass and rate_target_pass
            else "V014_2_HIGH_SPEED_FUSION_QUALITY_PASS_RATE_LIMITED"
            if quality_pass
            else "V014_2_HIGH_SPEED_FUSION_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "scene": CONFIG["scene"],
        "scene_sha256": CONFIG["scene_sha256"],
        "target_speed_m_s": args.speed,
        "measured_ground_truth_speed_m_s": end_to_end_speed,
        "measured_ground_truth_steady_speed_m_s": steady_speed,
        "truth_speed_samples": [
            {
                "relative_s": float(relative_times[index + 1]),
                "speed_m_s": float(truth_speeds[index]),
                "unique_time_step": bool(truth_speed_unique[index]),
            }
            for index in range(len(truth_speeds))
        ],
        "displacement_m": (stop_position - start_position).tolist(),
        "simulation_span_s": simulation_span,
        "message_counts": message_counts,
        "rates": rate_map,
        "quality_pass": quality_pass,
        "five_hz_wall_rate_target_pass": rate_target_pass,
        "captures": captures,
        "capture_statistics": {
            "count": len(captures),
            "visible_points_mean": float(np.mean(visible)) if visible else 0.0,
            "visible_points_max": int(max(visible)) if visible else 0,
            "points_inside_image_mean": float(np.mean(inside)) if inside else 0.0,
            "image_delta_mean_s": float(np.mean(deltas)) if deltas else None,
            "image_delta_max_s": float(np.max(deltas)) if deltas else None,
            "translation_uncertainty_mean_m": (
                float(np.mean(deltas) * steady_speed) if deltas else None
            ),
            "translation_uncertainty_max_m": (
                float(np.max(deltas) * steady_speed) if deltas else None
            ),
        },
        "fusion_status_before": stats_before,
        "limitations": [
            "Image and LiDAR are matched at frame level; RTX LiDAR has no trustworthy per-point timestamps.",
            "The uncertainty values are translation bounds from timestamp mismatch, not measured pixel RMS.",
            "No independent field point-to-pixel correspondences exist, so dynamic pixel RMS is not claimed.",
        ],
    }
    output = OUTPUT / "RESULT.json"
    output.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                key: result[key]
                for key in (
                    "status",
                    "target_speed_m_s",
                    "measured_ground_truth_speed_m_s",
                    "measured_ground_truth_steady_speed_m_s",
                    "displacement_m",
                    "rates",
                    "capture_statistics",
                )
            },
            indent=2,
        )
    )
    node.destroy_node()
    rclpy.shutdown()
    return 0 if quality_pass else 1


def stream_stamp(message) -> float:
    try:
        return stamp(message)
    except AttributeError:
        return 0.0


if __name__ == "__main__":
    raise SystemExit(main())
