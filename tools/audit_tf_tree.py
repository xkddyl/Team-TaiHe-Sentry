#!/usr/bin/env python3
"""Audit the V015 navigation TF hierarchy."""

from __future__ import annotations

import argparse
import json
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/tf_audit"


class TfAudit(Node):
    def __init__(self):
        super().__init__("v015_tf_audit")
        self.buffer = Buffer(cache_time=Duration(seconds=30.0))
        reliable = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=200,
        )
        self.create_subscription(TFMessage, "/tf", self.on_tf, reliable)
        static_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=200,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            TFMessage, "/tf_static", self.on_tf_static, static_qos
        )

    def on_tf(self, message):
        for transform in message.transforms:
            self.buffer.set_transform(transform, "v015_audit")

    def on_tf_static(self, message):
        for transform in message.transforms:
            self.buffer.set_transform_static(transform, "v015_audit_static")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=12.0)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = TfAudit()
    started = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() - started < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        frames_yaml = node.buffer.all_frames_as_yaml()
        parents = {}
        for line in frames_yaml.splitlines():
            if not line or ":" not in line:
                continue
            name = line.split(":", 1)[0].strip()
            if name:
                parents[name] = None
        lookups = {}
        for target, source in (
            ("map", "odom"),
            ("odom", "base_link"),
            ("base_link", "mid360_link"),
            ("base_link", "camera_optical_frame"),
            ("base_link", "imu_link"),
        ):
            try:
                transform = node.buffer.lookup_transform(
                    target, source, rclpy.time.Time()
                )
                lookups[f"{target}<-{source}"] = {
                    "available": True,
                    "stamp": {
                        "sec": transform.header.stamp.sec,
                        "nanosec": transform.header.stamp.nanosec,
                    },
                }
            except Exception as exc:
                lookups[f"{target}<-{source}"] = {
                    "available": False,
                    "error": str(exc),
                }
        checks = {
            "map_frame_present": "map" in frames_yaml,
            "odom_frame_present": "odom" in frames_yaml,
            "base_frame_present": "base_link" in frames_yaml,
            "lookups_available": all(
                row["available"] for row in lookups.values()
            ),
        }
        result = {
            "schema": "S-ROS-FUSION-01-V015-3-TF-AUDIT-001",
            "status": (
                "V015_TF_AUDIT_PASS"
                if all(checks.values())
                else "V015_TF_AUDIT_FAIL"
            ),
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "frames_yaml": frames_yaml,
            "lookups": lookups,
            "checks": checks,
            "ownership": {
                "map_to_odom": "/sentry_slam",
                "odom_to_base_link": "/sentry_slam",
                "mechanical_tree": "/sentry_tf_timestamp_bridge and Isaac tf_static",
                "ground_truth_world_to_base": "/tf_ground_truth only",
            },
        }
        (OUTPUT / "RESULT.json").write_text(
            json.dumps(result, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        print(json.dumps(result))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

