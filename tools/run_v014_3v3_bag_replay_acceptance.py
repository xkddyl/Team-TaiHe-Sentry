#!/usr/bin/env python3
"""Replay a V014-2 bag in an isolated ROS domain and validate delivery."""

from __future__ import annotations

import argparse
import json
import math
import os
import struct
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
DEFAULT_BAG = ROOT / "bags" / "v014_3v3_projection_20261126_193204"
DEFAULT_OUTPUT = ROOT / "runs" / "v014_3v3_bag_replay"

TOPIC_TYPES = {
    "/clock": Clock,
    "/sentry/cmd_vel": Twist,
    "/sentry/control_status": String,
    "/sentry/joint_states": JointState,
    "/sentry/odom": Odometry,
    "/sentry/ground_truth/odom": Odometry,
    "/sentry/camera/image_raw": Image,
    "/sentry/camera/camera_info": CameraInfo,
    "/sentry/lidar/points": PointCloud2,
    "/sentry/imu": Imu,
    "/sentry/fusion/colored_points": PointCloud2,
    "/sentry/fusion/lidar_projection/image": Image,
    "/sentry/fusion/lidar_projection/stats": String,
    "/tf": TFMessage,
    "/tf_static": TFMessage,
}

REQUIRED_TOPICS = (
    "/clock",
    "/sentry/joint_states",
    "/sentry/odom",
    "/sentry/ground_truth/odom",
    "/sentry/camera/image_raw",
    "/sentry/camera/camera_info",
    "/sentry/lidar/points",
    "/sentry/imu",
    "/sentry/fusion/colored_points",
    "/sentry/fusion/lidar_projection/image",
    "/sentry/fusion/lidar_projection/stats",
    "/tf",
    "/tf_static",
)


def stamp_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def finite3(values) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def pointcloud_layout(message: PointCloud2) -> dict:
    fields = {
        field.name: {
            "offset": int(field.offset),
            "datatype": int(field.datatype),
        }
        for field in message.fields
    }
    return {
        "width": int(message.width),
        "height": int(message.height),
        "point_step": int(message.point_step),
        "is_bigendian": bool(message.is_bigendian),
        "frame_id": message.header.frame_id,
        "stamp_s": stamp_seconds(message.header.stamp),
        "fields": fields,
        "data_bytes": len(message.data),
    }


def has_nonblack_rgb(message: PointCloud2, max_points: int = 2000) -> bool:
    layout = {field.name: field for field in message.fields}
    rgb_field = layout.get("rgb") or layout.get("rgba")
    if rgb_field is None or message.point_step <= 0:
        return False
    endian = ">" if message.is_bigendian else "<"
    limit = min(int(message.width) * int(message.height), max_points)
    for index in range(max(limit, 0)):
        offset = index * message.point_step + int(rgb_field.offset)
        if offset + 4 > len(message.data):
            break
        packed = struct.unpack_from(endian + "I", message.data, offset)[0]
        if packed & 0x00FFFFFF:
            return True
    return False


def make_qos(topic: str) -> QoSProfile:
    if topic == "/tf_static":
        return QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=30,
        )
    return QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        durability=QoSDurabilityPolicy.VOLATILE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=30,
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--domain-id", type=int, default=58)
    parser.add_argument("--rate", type=float, default=2.0)
    parser.add_argument("--timeout", type=float, default=180.0)
    args = parser.parse_args()

    bag = args.bag.resolve()
    output_dir = args.output_dir.resolve()
    if not bag.is_dir():
        raise SystemExit(f"Bag directory not found: {bag}")
    if not (bag / "metadata.yaml").is_file():
        raise SystemExit(f"Bag metadata missing: {bag / 'metadata.yaml'}")
    if args.domain_id in (0, 57):
        raise SystemExit("Replay validation must use a domain isolated from live V014")

    output_dir.mkdir(parents=True, exist_ok=True)
    play_log_path = output_dir / "bag_play.log"
    result_path = output_dir / "RESULT.json"
    counts: Counter[str] = Counter()
    first_stamp: dict[str, float] = {}
    last_stamp: dict[str, float] = {}
    latest: dict[str, dict] = {}
    colored_nonblack = False

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(args.domain_id)
    env.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")

    rclpy.init(args=None)
    node = rclpy.create_node("v014_3v3_bag_replay_acceptance")

    def header_stamp(message) -> float | None:
        if hasattr(message, "header"):
            return stamp_seconds(message.header.stamp)
        if isinstance(message, TFMessage) and message.transforms:
            return stamp_seconds(message.transforms[0].header.stamp)
        return None

    def callback(topic: str, message) -> None:
        nonlocal colored_nonblack
        counts[topic] += 1
        stamp = header_stamp(message)
        if stamp is not None:
            first_stamp.setdefault(topic, stamp)
            last_stamp[topic] = stamp

        if topic == "/sentry/joint_states":
            latest[topic] = {
                "stamp_s": stamp,
                "name_count": len(message.name),
                "position_count": len(message.position),
                "velocity_count": len(message.velocity),
                "names": list(message.name),
                "finite_positions": all(
                    math.isfinite(float(value)) for value in message.position
                ),
            }
        elif topic in ("/sentry/odom", "/sentry/ground_truth/odom"):
            pose = message.pose.pose
            twist = message.twist.twist
            latest[topic] = {
                "stamp_s": stamp,
                "frame_id": message.header.frame_id,
                "child_frame_id": message.child_frame_id,
                "position": [pose.position.x, pose.position.y, pose.position.z],
                "linear_twist": [
                    twist.linear.x,
                    twist.linear.y,
                    twist.linear.z,
                ],
            }
        elif topic == "/sentry/camera/image_raw":
            latest[topic] = {
                "stamp_s": stamp,
                "frame_id": message.header.frame_id,
                "width": int(message.width),
                "height": int(message.height),
                "encoding": message.encoding,
                "data_bytes": len(message.data),
            }
        elif topic == "/sentry/camera/camera_info":
            latest[topic] = {
                "stamp_s": stamp,
                "frame_id": message.header.frame_id,
                "width": int(message.width),
                "height": int(message.height),
                "k": [float(value) for value in message.k],
                "d": [float(value) for value in message.d],
                "p": [float(value) for value in message.p],
            }
        elif topic == "/sentry/lidar/points":
            latest[topic] = pointcloud_layout(message)
        elif topic == "/sentry/fusion/colored_points":
            layout = pointcloud_layout(message)
            layout["has_nonblack_rgb"] = has_nonblack_rgb(message)
            colored_nonblack = colored_nonblack or layout["has_nonblack_rgb"]
            latest[topic] = layout
        elif topic == "/sentry/fusion/lidar_projection/image":
            latest[topic] = {
                "stamp_s": stamp,
                "frame_id": message.header.frame_id,
                "width": int(message.width),
                "height": int(message.height),
                "encoding": message.encoding,
                "data_bytes": len(message.data),
            }
        elif topic == "/sentry/fusion/lidar_projection/stats":
            try:
                latest[topic] = json.loads(message.data)
            except json.JSONDecodeError:
                latest[topic] = {"raw": message.data[:500]}
        elif topic == "/sentry/imu":
            latest[topic] = {
                "stamp_s": stamp,
                "frame_id": message.header.frame_id,
                "finite_angular_velocity": finite3(
                    (
                        message.angular_velocity.x,
                        message.angular_velocity.y,
                        message.angular_velocity.z,
                    )
                ),
                "finite_linear_acceleration": finite3(
                    (
                        message.linear_acceleration.x,
                        message.linear_acceleration.y,
                        message.linear_acceleration.z,
                    )
                ),
            }
        elif topic in ("/tf", "/tf_static"):
            latest[topic] = {
                "stamp_s": stamp,
                "transform_count": len(message.transforms),
                "frames": [
                    [item.header.frame_id, item.child_frame_id]
                    for item in message.transforms[:30]
                ],
            }
        elif topic == "/clock":
            latest[topic] = {"clock_s": stamp_seconds(message.clock)}
        elif topic == "/sentry/control_status":
            try:
                latest[topic] = json.loads(message.data)
            except json.JSONDecodeError:
                latest[topic] = {"raw": message.data[:500]}
        elif topic == "/sentry/cmd_vel":
            latest[topic] = {
                "linear": [
                    message.linear.x,
                    message.linear.y,
                    message.linear.z,
                ],
                "angular": [
                    message.angular.x,
                    message.angular.y,
                    message.angular.z,
                ],
            }

    subscriptions = []
    for topic, message_type in TOPIC_TYPES.items():
        subscriptions.append(
            node.create_subscription(
                message_type,
                topic,
                lambda message, topic=topic: callback(topic, message),
                make_qos(topic),
            )
        )

    # Allow DDS discovery before the bag begins publishing /tf_static.
    discovery_deadline = time.monotonic() + 3.0
    while time.monotonic() < discovery_deadline:
        rclpy.spin_once(node, timeout_sec=0.05)

    command = [
        "ros2",
        "bag",
        "play",
        str(bag),
        "--rate",
        str(args.rate),
        "--topics",
        *TOPIC_TYPES.keys(),
    ]
    started_at = time.monotonic()
    with play_log_path.open("w", encoding="utf-8") as play_log:
        play_log.write("COMMAND: " + " ".join(command) + "\n")
        play_log.write(f"ROS_DOMAIN_ID={args.domain_id}\n")
        play_log.flush()
        process = subprocess.Popen(
            command,
            cwd=ROOT,
            env=env,
            stdout=play_log,
            stderr=subprocess.STDOUT,
            text=True,
        )
        deadline = started_at + args.timeout
        while process.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
        timed_out = process.poll() is None
        if timed_out:
            process.terminate()
            try:
                process.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5.0)

        # Drain DDS queues after the player exits.
        drain_deadline = time.monotonic() + 3.0
        while time.monotonic() < drain_deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

    graph_topics = {
        name for name, _types in node.get_topic_names_and_types()
    }
    missing = [topic for topic in REQUIRED_TOPICS if counts[topic] == 0]
    checks = {
        "player_exit_zero": process.returncode == 0,
        "not_timed_out": not timed_out,
        "all_required_topics_received": not missing,
        "camera_image_nonempty": (
            latest.get("/sentry/camera/image_raw", {}).get("data_bytes", 0) > 0
        ),
        "camera_info_valid": (
            latest.get("/sentry/camera/camera_info", {}).get("width", 0) > 0
            and latest.get("/sentry/camera/camera_info", {}).get("k", [0])[0] > 0
        ),
        "lidar_nonempty": (
            latest.get("/sentry/lidar/points", {}).get("width", 0) > 0
            and latest.get("/sentry/lidar/points", {}).get("data_bytes", 0) > 0
        ),
        "imu_finite": (
            latest.get("/sentry/imu", {}).get("finite_angular_velocity", False)
            and latest.get("/sentry/imu", {}).get("finite_linear_acceleration", False)
        ),
        "joint_state_10_dof": (
            latest.get("/sentry/joint_states", {}).get("name_count") == 10
            and latest.get("/sentry/joint_states", {}).get("position_count") == 10
            and latest.get("/sentry/joint_states", {}).get("finite_positions", False)
        ),
        "odometry_valid": (
            latest.get("/sentry/odom", {}).get("frame_id") == "odom"
            and all(
                math.isfinite(float(value))
                for value in latest.get("/sentry/odom", {}).get("position", [math.nan])
            )
        ),
        "colored_points_nonempty": (
            latest.get("/sentry/fusion/colored_points", {}).get("width", 0) > 0
        ),
        "colored_points_nonblack_rgb": colored_nonblack,
        "projection_image_nonempty": (
            latest.get("/sentry/fusion/lidar_projection/image", {}).get(
                "data_bytes", 0
            )
            > 0
        ),
        "projection_stats_parsed": isinstance(
            latest.get("/sentry/fusion/lidar_projection/stats"), dict
        ),
        "dynamic_tf_received": (
            latest.get("/tf", {}).get("transform_count", 0) > 0
        ),
        "static_tf_received": (
            latest.get("/tf_static", {}).get("transform_count", 0) > 0
        ),
        "clock_received": latest.get("/clock", {}).get("clock_s", 0) > 0,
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
        "bag_metadata": str(bag / "metadata.yaml"),
        "ros_domain_id": args.domain_id,
        "rmw_implementation": env.get("RMW_IMPLEMENTATION"),
        "playback_rate": args.rate,
        "observed_wall_duration_s": time.monotonic() - started_at,
        "player_returncode": process.returncode,
        "timed_out": timed_out,
        "play_log": str(play_log_path),
        "missing_topics": missing,
        "topic_counts": dict(sorted(counts.items())),
        "topic_stamp_ranges_s": {
            topic: {
                "first": first_stamp.get(topic),
                "last": last_stamp.get(topic),
            }
            for topic in sorted(counts)
        },
        "latest": latest,
        "graph_topics_after_play": sorted(graph_topics),
        "checks": checks,
    }
    result_path.write_text(
        json.dumps(result, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result, indent=2, ensure_ascii=False))

    for subscription in subscriptions:
        node.destroy_subscription(subscription)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if status.endswith("_PASS") else 1


if __name__ == "__main__":
    raise SystemExit(main())
