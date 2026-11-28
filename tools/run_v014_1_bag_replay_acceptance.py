#!/usr/bin/env python3
"""Replay the bounded V014.1 bag in an isolated ROS domain."""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_BAG = ROOT / "bags/v014_1_final_10s_20261126_223049"
OUTPUT = ROOT / "runs/v014_1_bag_replay"
TOPICS = {
    "/clock": Clock,
    "/sentry/cmd_vel": Twist,
    "/sentry/control_status": String,
    "/sentry/joint_states": JointState,
    "/sentry/odom": Odometry,
    "/sentry/ground_truth/odom": Odometry,
    "/v014_1_record/camera/image_preview_720x540": Image,
    "/sentry/camera/camera_info": CameraInfo,
    "/sentry/lidar/points": PointCloud2,
    "/sentry/imu": Imu,
    "/sentry/fusion/colored_points": PointCloud2,
    "/v014_1_record/fusion/lidar_projection/image_preview_720x540": Image,
    "/sentry/fusion/lidar_projection/stats": String,
    "/tf": TFMessage,
    "/tf_static": TFMessage,
}


def stamp(message):
    if isinstance(message, Clock):
        value = message.clock
    elif isinstance(message, TFMessage):
        if not message.transforms:
            return 0.0
        value = message.transforms[0].header.stamp
    elif hasattr(message, "header"):
        value = message.header.stamp
    else:
        return 0.0
    return float(value.sec) + float(value.nanosec) * 1.0e-9


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
    parser.add_argument("--domain-id", type=int, default=58)
    parser.add_argument("--rate", type=float, default=2.0)
    args = parser.parse_args()
    bag = args.bag.resolve()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    if args.domain_id in (0, 57):
        raise SystemExit("Replay domain must be isolated from live domain 57")

    rclpy.init()
    node = rclpy.create_node("v014_1_bag_replay_acceptance")
    counts = Counter()
    latest = {}
    best_effort = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=20,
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

    def callback(topic, message):
        counts[topic] += 1
        latest[topic] = {
            "stamp_s": stamp(message),
            "frame_id": getattr(getattr(message, "header", None), "frame_id", None),
        }

    for topic, message_type in TOPICS.items():
        node.create_subscription(
            message_type,
            topic,
            lambda message, topic=topic: callback(topic, message),
            static if topic == "/tf_static" else reliable,
        )
    discovery_end = time.monotonic() + 3.0
    while time.monotonic() < discovery_end:
        rclpy.spin_once(node, timeout_sec=0.05)

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(args.domain_id)
    env.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    process = subprocess.Popen(
        [
            "ros2",
            "bag",
            "play",
            str(bag),
            "--rate",
            str(args.rate),
            "--topics",
            *TOPICS.keys(),
        ],
        cwd=ROOT,
        env=env,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    deadline = time.monotonic() + 180.0
    while process.poll() is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    timed_out = process.poll() is None
    if timed_out:
        process.terminate()
        process.wait(timeout=10)
    log = process.stdout.read() if process.stdout else ""
    (OUTPUT / "bag_play.log").write_text(log, encoding="utf-8")
    drain = time.monotonic() + 2.0
    while time.monotonic() < drain:
        rclpy.spin_once(node, timeout_sec=0.05)
    missing = [topic for topic in TOPICS if counts[topic] == 0]
    checks = {
        "player_exit_zero": process.returncode == 0,
        "not_timed_out": not timed_out,
        "all_topics_received": not missing,
        "camera_preview_nonempty": counts[
            "/v014_1_record/camera/image_preview_720x540"
        ]
        > 0,
        "projection_preview_nonempty": counts[
            "/v014_1_record/fusion/lidar_projection/image_preview_720x540"
        ]
        > 0,
        "lidar_nonempty": counts["/sentry/lidar/points"] > 0,
        "imu_nonempty": counts["/sentry/imu"] > 0,
        "colored_points_nonempty": counts[
            "/sentry/fusion/colored_points"
        ]
        > 0,
        "joint_state_nonempty": counts["/sentry/joint_states"] > 0,
        "odom_nonempty": counts["/sentry/odom"] > 0,
        "tf_static_received": counts["/tf_static"] > 0,
    }
    status = (
        "V014_2_BAG_REPLAY_SUBSCRIBER_PASS"
        if all(checks.values())
        else "V014_2_BAG_REPLAY_SUBSCRIBER_FAIL"
    )
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-BAG-REPLAY-001",
        "status": status,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "bag": str(bag),
        "ros_domain_id": args.domain_id,
        "playback_rate": args.rate,
        "player_returncode": process.returncode,
        "timed_out": timed_out,
        "missing_topics": missing,
        "topic_counts": dict(sorted(counts.items())),
        "latest": latest,
        "checks": checks,
        "recording_note": "Images are 1 Hz 720x540 previews; non-image streams are unthrottled.",
    }
    output = OUTPUT / "RESULT.json"
    output.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
