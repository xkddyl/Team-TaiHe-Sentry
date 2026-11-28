#!/usr/bin/env python3
"""600-second bounded segmented-motion full-sensor stability test."""

from __future__ import annotations

import argparse
import csv
import json
import math
import time
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import psutil
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v015_2_motion_soak"


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class MotionSoak(Node):
    def __init__(self):
        super().__init__(
            "v015_2_motion_soak",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        sensor = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=3,
        )
        reliable = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=30,
        )
        self.counts = defaultdict(int)
        self.last_sim = {}
        self.max_interval = defaultdict(float)
        self.invalid = defaultdict(int)
        self.latest_truth = None
        self.latest_control = {}
        self.truth_samples = []
        self.command_publisher = self.create_publisher(
            Twist, "/sentry/cmd_vel", reliable
        )
        subscriptions = (
            ("clock", Clock, "/clock", sensor),
            ("camera", Image, "/sentry/camera/image_raw", sensor),
            ("camera_info", CameraInfo, "/sentry/camera/camera_info", sensor),
            ("lidar", PointCloud2, "/sentry/lidar/points", sensor),
            ("imu", Imu, "/sentry/imu", sensor),
            ("joint", JointState, "/sentry/joint_states", reliable),
            ("odom", Odometry, "/sentry/odom", reliable),
            ("truth", Odometry, "/sentry/ground_truth/odom", reliable),
            ("slam", Odometry, "/sentry/slam/odom", reliable),
            ("fusion", String, "/sentry/fusion/lidar_projection/stats", reliable),
            ("overlay", Image, "/sentry/fusion/lidar_projection/image", sensor),
            ("projection", Image, "/sentry/fusion/projection_only/image", sensor),
            ("depth", Image, "/sentry/fusion/sparse_depth/image", sensor),
            ("mask", Image, "/sentry/fusion/sparse_depth/mask", sensor),
            ("colored", PointCloud2, "/sentry/fusion/colored_points", sensor),
            ("tf", TFMessage, "/tf", reliable),
            ("control", String, "/sentry/control_status", reliable),
        )
        for key, message_type, topic, qos in subscriptions:
            self.create_subscription(
                message_type,
                topic,
                lambda message, name=key: self.on_message(name, message),
                qos,
            )

    def on_message(self, key, message):
        self.counts[key] += 1
        if key == "control":
            self.latest_control = json.loads(message.data)
        if key == "truth":
            self.latest_truth = message
            self.truth_samples.append(
                {
                    "stamp_s": stamp_seconds(message.header.stamp),
                    "position": [
                        float(message.pose.pose.position.x),
                        float(message.pose.pose.position.y),
                        float(message.pose.pose.position.z),
                    ],
                    "twist": [
                        float(message.twist.twist.linear.x),
                        float(message.twist.twist.linear.y),
                        float(message.twist.twist.angular.z),
                    ],
                }
            )
        if key == "clock":
            stamp = stamp_seconds(message.clock)
        elif hasattr(message, "header"):
            stamp = stamp_seconds(message.header.stamp)
        else:
            stamp = time.time()
        previous = self.last_sim.get(key)
        if previous is not None and stamp > previous:
            self.max_interval[key] = max(
                self.max_interval[key], stamp - previous
            )
        if stamp <= 0 or not math.isfinite(stamp):
            self.invalid[key] += 1
        self.last_sim[key] = stamp

    def publish(self, vx, vy, wz):
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(wz)
        self.command_publisher.publish(message)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=600.0)
    parser.add_argument("--motion-segment", type=float, default=8.0)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = MotionSoak()
    started = time.monotonic()
    next_segment = started
    next_report = started + 60.0
    forward = True
    motion_time = 0.0
    interrupts = []
    cpu_samples = []
    ram_samples = []
    last_resource = 0.0
    try:
        while rclpy.ok() and time.monotonic() - started < args.duration:
            now = time.monotonic()
            if now >= next_segment:
                forward = not forward
                next_segment += args.motion_segment
            command = (0.20 if forward else -0.20, 0.0, 0.0)
            node.publish(*command)
            motion_time += 0.1
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.latest_truth is not None:
                p = node.latest_truth.pose.pose.position
                if not (3.8 <= p.x <= 5.6 and -3.4 <= p.y <= 0.5):
                    node.publish(0.0, 0.0, 0.0)
                    interrupts.append(
                        {
                            "wall_s": now - started,
                            "reason": "SAFE_CORRIDOR_EXCEEDED",
                            "x": float(p.x),
                            "y": float(p.y),
                        }
                    )
                    break
            if now - last_resource >= 1.0:
                cpu_samples.append(psutil.cpu_percent(interval=None))
                ram_samples.append(psutil.virtual_memory().percent)
                last_resource = now
            if now >= next_report:
                print(
                    json.dumps(
                        {
                            "elapsed_s": now - started,
                            "counts": dict(node.counts),
                            "interrupts": interrupts,
                        }
                    ),
                    flush=True,
                )
                next_report += 60.0
    finally:
        node.publish(0.0, 0.0, 0.0)
    settle_deadline = time.monotonic() + 1.5
    while rclpy.ok() and time.monotonic() < settle_deadline:
        node.publish(0.0, 0.0, 0.0)
        rclpy.spin_once(node, timeout_sec=0.05)
    elapsed = time.monotonic() - started
    truth = np.asarray(
        [row["position"][:2] for row in node.truth_samples], dtype=float
    )
    truth_times = np.asarray(
        [row["stamp_s"] for row in node.truth_samples], dtype=float
    )
    path_length = (
        float(np.sum(np.linalg.norm(np.diff(truth, axis=0), axis=1)))
        if len(truth) > 1
        else 0.0
    )
    final_zero = (
        node.latest_control.get("command") == [0.0, 0.0, 0.0]
        and bool(node.latest_control.get("wheel_target_rad_s"))
        and all(
            abs(float(value)) < 1.0e-6
            for value in node.latest_control["wheel_target_rad_s"].values()
        )
    )
    required = (
        "clock",
        "camera",
        "camera_info",
        "lidar",
        "imu",
        "joint",
        "odom",
        "truth",
        "slam",
        "fusion",
        "overlay",
        "projection",
        "depth",
        "mask",
        "colored",
        "tf",
        "control",
    )
    checks = {
        "duration_complete": elapsed >= args.duration,
        "segmented_motion_active": path_length >= 5.0,
        "all_required_topics_active": all(
            node.counts[key] > 0 for key in required
        ),
        "no_invalid_timestamps": all(
            value == 0 for value in node.invalid.values()
        ),
        "no_safety_interrupt": not interrupts,
        "final_zero_command": final_zero,
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-MOTION-SOAK-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_2_600S_SEGMENTED_MOTION_SOAK_PASS"
            if all(checks.values())
            else "V015_2_600S_SEGMENTED_MOTION_SOAK_FAIL"
        ),
        "wall_duration_s": elapsed,
        "motion_command_wall_time_s": motion_time,
        "truth_path_m": path_length,
        "counts": dict(node.counts),
        "wall_rates_hz": {
            key: value / elapsed for key, value in node.counts.items()
        },
        "max_topic_intervals": dict(node.max_interval),
        "invalid_timestamps": dict(node.invalid),
        "interrupts": interrupts,
        "system_cpu_percent_mean": (
            float(np.mean(cpu_samples)) if cpu_samples else None
        ),
        "system_cpu_percent_peak": (
            float(np.max(cpu_samples)) if cpu_samples else None
        ),
        "system_ram_percent_mean": (
            float(np.mean(ram_samples)) if ram_samples else None
        ),
        "system_ram_percent_peak": (
            float(np.max(ram_samples)) if ram_samples else None
        ),
        "checks": checks,
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    with (OUTPUT / "truth_samples.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(
            stream, fieldnames=("stamp_s", "position", "twist")
        )
        writer.writeheader()
        writer.writerows(node.truth_samples)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    print(json.dumps({key: result[key] for key in (
        "status", "wall_duration_s", "truth_path_m", "checks"
    )}))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
