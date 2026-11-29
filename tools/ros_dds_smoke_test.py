#!/usr/bin/env python3
"""Bounded ROS 2 DDS publish/subscribe smoke test without Isaac Sim."""

from __future__ import annotations

import argparse
import json
import os
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT
        / "runs/dds_same_process"
        / f"{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}-{os.getpid()}.json",
    )
    args = parser.parse_args()
    if args.output.exists():
        raise SystemExit(f"refusing to overwrite DDS receipt: {args.output}")
    rclpy.init()
    node = rclpy.create_node("v016_dds_smoke")
    reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    received = []
    publisher = node.create_publisher(String, "/v016/dds_smoke", reliable)
    node.create_subscription(
        String,
        "/v016/dds_smoke",
        lambda message: received.append(message.data),
        reliable,
    )
    payload = f"v016-{time.time_ns()}"
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline and payload not in received:
        publisher.publish(String(data=payload))
        rclpy.spin_once(node, timeout_sec=0.05)
    success = payload in received
    result = {
        "schema": "TAIHE-SENTRY-V016-DDS-SMOKE-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "status": "DDS_TEST_PASS" if success else "DDS_TEST_FAIL",
        "topic": "/v016/dds_smoke",
        "payload_sha256_source_length": len(payload),
        "received_count": len(received),
        "test_class": "SAME_PROCESS_SELF_LOOPBACK",
        "cross_process": False,
        "isaac_communication": False,
        "scope": "Same-process ROS 2 DDS self-loopback only; not cross-process, Isaac, or physical validation.",
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if success else 1)


if __name__ == "__main__":
    main()
