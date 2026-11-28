#!/usr/bin/env python3
"""Probe V014 ROS graph endpoints and real message samples."""

from __future__ import annotations

import argparse
import json
import time
from collections import Counter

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
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage


TOPIC_TYPES = {
    "/clock": Clock,
    "/sentry/cmd_vel": Twist,
    "/sentry/emergency_stop": Bool,
    "/sentry/joint_states": JointState,
    "/sentry/odom": Odometry,
    "/sentry/control_status": String,
    "/sentry/camera/image_raw": Image,
    "/sentry/camera/camera_info": CameraInfo,
    "/sentry/lidar/points": PointCloud2,
    "/sentry/imu": Imu,
    "/sentry/fusion/colored_points": PointCloud2,
    "/sentry/fusion/lidar_projection/image": Image,
    "/sentry/fusion/lidar_projection/stats": String,
    "/sentry/ground_truth/odom": Odometry,
    "/tf": TFMessage,
    "/tf_static": TFMessage,
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=3.0)
    parser.add_argument("--require-live", action="store_true")
    args = parser.parse_args()
    rclpy.init(args=None)
    node = rclpy.create_node("v014_topic_probe")
    counts = Counter()
    latest = {}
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

    def callback(topic, message):
        counts.update([topic])
        if topic == "/sentry/joint_states":
            latest[topic] = {
                "stamp_s": message.header.stamp.sec
                + message.header.stamp.nanosec * 1.0e-9,
                "count": len(message.name),
                "names": list(message.name),
            }
        elif topic in (
            "/sentry/odom",
            "/sentry/ground_truth/odom",
        ):
            latest[topic] = {
                "stamp_s": message.header.stamp.sec
                + message.header.stamp.nanosec * 1.0e-9,
                "frame_id": message.header.frame_id,
                "child_frame_id": message.child_frame_id,
                "position": [
                    message.pose.pose.position.x,
                    message.pose.pose.position.y,
                    message.pose.pose.position.z,
                ],
            }
        elif topic == "/sentry/control_status":
            try:
                latest[topic] = json.loads(message.data)
            except json.JSONDecodeError:
                latest[topic] = {"raw": message.data}
        elif topic == "/sentry/lidar/points":
            latest[topic] = {
                "stamp_s": message.header.stamp.sec
                + message.header.stamp.nanosec * 1.0e-9,
                "width": message.width,
                "frame_id": message.header.frame_id,
            }
        elif topic == "/tf":
            latest[topic] = {
                "stamp_s": message.transforms[-1].header.stamp.sec
                + message.transforms[-1].header.stamp.nanosec * 1.0e-9
                if message.transforms
                else None,
                "edge_count": len(message.transforms),
            }

    subscriptions = []
    for topic, message_type in TOPIC_TYPES.items():
        qos = (
            static_qos
            if topic == "/tf_static"
            else reliable_qos
            if topic
            in (
                "/sentry/cmd_vel",
                "/sentry/emergency_stop",
                "/sentry/joint_states",
                "/sentry/odom",
                "/sentry/control_status",
                "/sentry/fusion/colored_points",
                "/sentry/fusion/lidar_projection/image",
                "/sentry/camera/image_raw",
                "/sentry/ground_truth/odom",
                "/tf",
            )
            else sensor_qos
        )
        subscriptions.append(
            node.create_subscription(
                message_type,
                topic,
                lambda message, topic=topic: callback(topic, message),
                qos,
            )
        )
    deadline = time.monotonic() + max(args.seconds, 0.0)
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    nodes = sorted(
        f"{namespace.rstrip('/')}/{name}"
        for name, namespace in node.get_node_names_and_namespaces()
    )
    graph_topics = {
        name: sorted(types)
        for name, types in node.get_topic_names_and_types()
    }
    topics = {}
    for topic in TOPIC_TYPES:
        publishers = node.get_publishers_info_by_topic(topic)
        subscribers = node.get_subscriptions_info_by_topic(topic)
        topics[topic] = {
            "present": topic in graph_topics,
            "publishers": len(publishers),
            "subscribers": len(subscribers),
            "publisher_nodes": sorted(
                f"{item.node_namespace.rstrip('/')}/{item.node_name}"
                for item in publishers
            ),
            "samples": counts.get(topic, 0),
            "latest": latest.get(topic),
        }
    core = (
        "/clock",
        "/sentry/joint_states",
        "/sentry/odom",
        "/sentry/control_status",
        "/sentry/camera/image_raw",
        "/sentry/lidar/points",
        "/sentry/imu",
        "/sentry/fusion/colored_points",
        "/tf",
        "/tf_static",
    )
    live = all(topics[topic]["samples"] > 0 for topic in core)
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-TOPIC-PROBE-001",
        "sample_window_s": args.seconds,
        "nodes": nodes,
        "topics": topics,
        "state": "RUNNING" if live else "STOPPED_OR_NO_NEW_MESSAGES",
        "core_topics": list(core),
    }
    print(json.dumps(result, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    if args.require_live and not live:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
