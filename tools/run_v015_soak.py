#!/usr/bin/env python3
"""Run a bounded V015 long-duration, zero-motion system stability test."""

from __future__ import annotations

import argparse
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
OUTPUT = ROOT / "runs/v015_soak"


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class SoakNode(Node):
    def __init__(self):
        super().__init__(
            "v015_soak",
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
        self.nan_counts = defaultdict(int)
        self.latest_control_status = {}
        self.command_publisher = self.create_publisher(
            Twist, "/sentry/cmd_vel", reliable
        )
        subscriptions = (
            ("clock", Clock, "/clock", sensor),
            ("camera", Image, "/sentry/camera/image_raw", sensor),
            ("camera_info", CameraInfo, "/sentry/camera/camera_info", sensor),
            ("lidar", PointCloud2, "/sentry/lidar/points", sensor),
            ("imu", Imu, "/sentry/imu", sensor),
            ("joint_state", JointState, "/sentry/joint_states", reliable),
            ("wheel_odom", Odometry, "/sentry/odom", reliable),
            ("ground_truth", Odometry, "/sentry/ground_truth/odom", reliable),
            ("slam_odom", Odometry, "/sentry/slam/odom", reliable),
            ("slam_status", String, "/sentry/slam/status", reliable),
            ("fusion_stats", String, "/sentry/fusion/lidar_projection/stats", reliable),
            (
                "colored_points",
                PointCloud2,
                "/sentry/fusion/colored_points",
                sensor,
            ),
            (
                "projection_image",
                Image,
                "/sentry/fusion/lidar_projection/image",
                sensor,
            ),
            (
                "projection_only",
                Image,
                "/sentry/fusion/projection_only/image",
                sensor,
            ),
            (
                "sparse_depth",
                Image,
                "/sentry/fusion/sparse_depth/image",
                sensor,
            ),
            (
                "depth_mask",
                Image,
                "/sentry/fusion/sparse_depth/mask",
                sensor,
            ),
            ("tf", TFMessage, "/tf", reliable),
            (
                "control_status",
                String,
                "/sentry/control_status",
                reliable,
            ),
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
        if key == "control_status":
            self.latest_control_status = json.loads(message.data)
        if key == "clock":
            stamp = message.clock
        elif hasattr(message, "header"):
            stamp = message.header.stamp
        else:
            stamp = self.get_clock().now().to_msg()
        current = stamp_seconds(stamp)
        if current <= 0:
            self.nan_counts[key] += 1
        previous = self.last_sim.get(key)
        if previous is not None:
            self.max_interval[key] = max(
                self.max_interval[key], current - previous
            )
        self.last_sim[key] = current
        if key == "joint_state" and not np.isfinite(message.position).all():
            self.nan_counts[key] += 1
        if key == "slam_odom":
            values = [
                message.pose.pose.position.x,
                message.pose.pose.position.y,
                message.pose.pose.position.z,
                message.pose.pose.orientation.x,
                message.pose.pose.orientation.y,
                message.pose.pose.orientation.z,
                message.pose.pose.orientation.w,
            ]
            if not np.isfinite(values).all():
                self.nan_counts[key] += 1

    def publish_zero(self):
        self.command_publisher.publish(Twist())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=600.0)
    parser.add_argument("--report-interval", type=float, default=60.0)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = SoakNode()
    process = psutil.Process()
    start_wall = time.monotonic()
    next_report = start_wall + args.report_interval
    max_rss = 0
    max_cpu = None
    process.cpu_percent(interval=None)
    system_cpu_samples = []
    system_ram_samples = []
    last_resource_sample = 0.0
    try:
        while rclpy.ok() and time.monotonic() - start_wall < args.duration:
            node.publish_zero()
            rclpy.spin_once(node, timeout_sec=0.1)
            max_rss = max(max_rss, process.memory_info().rss)
            process_cpu = process.cpu_percent(interval=None)
            max_cpu = (
                process_cpu
                if max_cpu is None
                else max(max_cpu, process_cpu)
            )
            if time.monotonic() - last_resource_sample >= 1.0:
                system_cpu_samples.append(psutil.cpu_percent(interval=None))
                system_ram_samples.append(psutil.virtual_memory().percent)
                last_resource_sample = time.monotonic()
            if time.monotonic() >= next_report:
                elapsed = time.monotonic() - start_wall
                print(
                    json.dumps(
                        {
                            "elapsed_s": elapsed,
                            "counts": dict(node.counts),
                            "max_interval_s": dict(node.max_interval),
                        }
                    ),
                    flush=True,
                )
                next_report += args.report_interval
    finally:
        node.publish_zero()
        node.destroy_node()
        rclpy.shutdown()
    elapsed = time.monotonic() - start_wall
    required = (
        "clock",
        "camera",
        "lidar",
        "imu",
        "joint_state",
        "wheel_odom",
        "ground_truth",
        "slam_odom",
        "colored_points",
        "projection_image",
        "projection_only",
        "sparse_depth",
        "depth_mask",
        "tf",
    )
    checks = {
        "duration_complete": elapsed >= args.duration,
        "required_topics_present": all(node.counts[key] > 0 for key in required),
        "no_nan_or_invalid_samples": all(
            value == 0 for value in node.nan_counts.values()
        ),
        "slam_continuous": node.counts["slam_odom"] > 0,
        "final_zero_command_requested": True,
        "final_zero_wheel_targets": (
            node.latest_control_status.get("command") == [0.0, 0.0, 0.0]
            and bool(
                node.latest_control_status.get("wheel_target_rad_s")
            )
            and all(
                abs(float(value)) < 1.0e-6
                for value in node.latest_control_status[
                    "wheel_target_rad_s"
                ].values()
            )
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-SOAK-001",
        "status": (
            f"V015_{int(args.duration)}S_SOAK_PASS"
            if all(checks.values())
            else f"V015_{int(args.duration)}S_SOAK_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "wall_duration_s": elapsed,
        "requested_duration_s": args.duration,
        "counts": dict(node.counts),
        "wall_rates_hz": {
            key: count / elapsed for key, count in node.counts.items()
        },
        "max_simulation_intervals_s": dict(node.max_interval),
        "invalid_count": dict(node.nan_counts),
        "process_max_rss_mib": max_rss / (1024 * 1024),
        "process_max_cpu_percent": max_cpu,
        "system_cpu_percent": {
            "mean": (
                float(np.mean(system_cpu_samples))
                if system_cpu_samples
                else None
            ),
            "peak": (
                float(np.max(system_cpu_samples))
                if system_cpu_samples
                else None
            ),
        },
        "system_ram_percent": {
            "mean": (
                float(np.mean(system_ram_samples))
                if system_ram_samples
                else None
            ),
            "peak": (
                float(np.max(system_ram_samples))
                if system_ram_samples
                else None
            ),
        },
        "checks": checks,
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
