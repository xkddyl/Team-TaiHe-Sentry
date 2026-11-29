#!/usr/bin/env python3
"""Run an actual two-process ROS 2 DDS synthetic-message smoke test."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path


def subscriber(topic, payload, output, timeout):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("v016_cross_process_subscriber")
    received = []
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(
        String,
        topic,
        lambda message: received.append(message.data),
        qos,
    )
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and payload not in received:
        rclpy.spin_once(node, timeout_sec=0.05)
    output.write_text(
        json.dumps(
            {
                "received": received,
                "success": payload in received,
            }
        ),
        encoding="utf-8",
    )
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if payload in received else 1)


def publisher(topic, payload, timeout):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("v016_cross_process_publisher")
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    publisher_object = node.create_publisher(String, topic, qos)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if publisher_object.get_subscription_count() > 0:
            for _ in range(5):
                publisher_object.publish(String(data=payload))
                rclpy.spin_once(node, timeout_sec=0.02)
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0)


def child(args):
    if args.role == "subscriber":
        subscriber(args.topic, args.payload, args.output, args.timeout)
    elif args.role == "publisher":
        publisher(args.topic, args.payload, args.timeout)
    else:
        raise SystemExit(2)


def parent(args):
    run_dir = args.run_dir.resolve()
    if run_dir.exists():
        raise SystemExit(f"refusing to overwrite run directory: {run_dir}")
    run_dir.mkdir(parents=True)
    subscriber_output = run_dir / "subscriber.json"
    subscriber_log = (run_dir / "subscriber.log").open(
        "w", encoding="utf-8"
    )
    publisher_log = (run_dir / "publisher.log").open(
        "w", encoding="utf-8"
    )
    common = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--topic",
        args.topic,
        "--payload",
        args.payload,
        "--timeout",
        str(args.timeout),
    ]
    subscriber_process = subprocess.Popen(
        [
            *common,
            "--role",
            "subscriber",
            "--output",
            str(subscriber_output),
        ],
        stdout=subscriber_log,
        stderr=subprocess.STDOUT,
        env=os.environ.copy(),
    )
    time.sleep(1.0)
    publisher_process = subprocess.Popen(
        [*common, "--role", "publisher"],
        stdout=publisher_log,
        stderr=subprocess.STDOUT,
        env=os.environ.copy(),
    )
    try:
        subscriber_rc = subscriber_process.wait(timeout=args.timeout + 5)
        publisher_rc = publisher_process.wait(timeout=args.timeout + 5)
    except subprocess.TimeoutExpired:
        for process in (publisher_process, subscriber_process):
            if process.poll() is None:
                process.terminate()
        for process in (publisher_process, subscriber_process):
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
        subscriber_rc = subscriber_process.returncode
        publisher_rc = publisher_process.returncode
    subscriber_log.close()
    publisher_log.close()
    received = json.loads(subscriber_output.read_text(encoding="utf-8"))
    success = (
        subscriber_rc == 0
        and publisher_rc == 0
        and received.get("success") is True
    )
    result = {
        "schema": "TAIHE-SENTRY-V016-CROSS-PROCESS-DDS-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "status": "DDS_CROSS_PROCESS_PASS" if success else "DDS_CROSS_PROCESS_FAIL",
        "test_class": "TWO_PROCESS_ROS2_DDS",
        "publisher_pid": publisher_process.pid,
        "subscriber_pid": subscriber_process.pid,
        "subscriber_returncode": subscriber_rc,
        "publisher_returncode": publisher_rc,
        "topic": args.topic,
        "payload_sha256": hashlib.sha256(
            args.payload.encode("utf-8")
        ).hexdigest(),
        "received_count": len(received.get("received", [])),
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID"),
        "rmw_implementation": os.environ.get("RMW_IMPLEMENTATION"),
        "isaac_communication": False,
        "physical_motion": False,
        "scope": "Two-process ROS 2 DDS synthetic-message transport only.",
    }
    (run_dir / "RESULT.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if success else 1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--role", choices=("parent", "subscriber", "publisher"), default="parent")
    parser.add_argument("--topic", default="/v016/cross_process_smoke")
    parser.add_argument("--payload", default="v016-cross-process-payload")
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--run-dir", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.role == "parent":
        if args.run_dir is None:
            parser.error("--run-dir is required for parent role")
        parent(args)
    elif args.role == "subscriber" and args.output is None:
        parser.error("--output is required for subscriber role")
    child(args)


if __name__ == "__main__":
    main()
