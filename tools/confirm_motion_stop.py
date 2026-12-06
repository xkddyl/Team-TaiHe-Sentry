#!/usr/bin/env python3
"""Publish zero commands and require measured four-wheel stop evidence."""

from __future__ import annotations

import argparse
import json
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from motion_stop_guard import evaluate_stop_evidence
from ros_message_evidence import build_stop_sample


def stamp(message):
    return float(message.header.stamp.sec) + float(
        message.header.stamp.nanosec
    ) * 1.0e-9


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output", type=Path, default=Path("runtime/stop_confirmation.json")
    )
    parser.add_argument("--timeout-wall-s", type=float, default=12.0)
    parser.add_argument("--minimum-hold-s", type=float, default=0.4)
    parser.add_argument("--maximum-sample-gap-s", type=float, default=0.5)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("sentry_stop_confirmation")
    reliable = QoSProfile(
        depth=30, reliability=ReliabilityPolicy.RELIABLE
    )
    publisher = node.create_publisher(Twist, "/sentry/cmd_vel", reliable)
    latest = {"truth": None, "status": None, "physx": None}
    samples = []
    rejected_messages = 0

    def on_status(message):
        nonlocal rejected_messages
        try:
            latest["status"] = json.loads(message.data)
        except (TypeError, json.JSONDecodeError):
            rejected_messages += 1

    node.create_subscription(
        Odometry,
        "/sentry/ground_truth/odom",
        lambda message: latest.__setitem__("truth", message),
        reliable,
    )
    node.create_subscription(String, "/sentry/control_status", on_status, reliable)
    node.create_subscription(
        TwistStamped,
        "/sentry/physx/root_twist",
        lambda message: latest.__setitem__("physx", message),
        reliable,
    )
    deadline = time.monotonic() + float(args.timeout_wall_s)
    last_stamp = None
    while time.monotonic() < deadline:
        publisher.publish(Twist())
        rclpy.spin_once(node, timeout_sec=0.02)
        if (
            latest["truth"] is None
            or latest["status"] is None
            or latest["physx"] is None
        ):
            continue
        current = stamp(latest["truth"])
        if last_stamp is not None and current <= last_stamp:
            continue
        last_stamp = current
        samples.append(
            build_stop_sample(
                latest["truth"],
                latest["status"],
                latest["physx"],
                time.monotonic(),
            )
        )
    result = evaluate_stop_evidence(
        samples,
        evaluation_wall_time_s=time.monotonic(),
        maximum_speed_m_s=0.05,
        maximum_wheel_target_rad_s=1.0e-3,
        maximum_wheel_actual_rad_s=0.10,
        maximum_evidence_age_s=0.50,
        maximum_sample_gap_s=float(args.maximum_sample_gap_s),
        minimum_hold_s=float(args.minimum_hold_s),
    )
    result.update(
        {
            "schema": "TAIHE-SENTRY-STOP-CONFIRMATION-001",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "rejected_status_messages": rejected_messages,
            "topics_available": {
                "ground_truth_odom": latest["truth"] is not None,
                "control_status": latest["status"] is not None,
                "physx_root_twist": latest["physx"] is not None,
            },
        }
    )
    args.output.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result, indent=2, allow_nan=False))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if result["status"] == "PASS" else 2


if __name__ == "__main__":
    raise SystemExit(main())
