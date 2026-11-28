#!/usr/bin/env python3
"""Exercise saved-map load and scan-to-map relocalization services."""

from __future__ import annotations

import argparse
import json
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import Trigger


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v015_relocalization"


class RelocalizationClient(Node):
    def __init__(self):
        super().__init__("v015_map_reload_test")
        self.estimate = None
        self.create_subscription(
            Odometry,
            "/sentry/slam/odom",
            lambda message: setattr(self, "estimate", message),
            20,
        )
        self.load_client = self.create_client(
            Trigger, "/sentry/slam/load_map"
        )
        self.relocalize_client = self.create_client(
            Trigger, "/sentry/slam/relocalize"
        )

    def call(self, client):
        if not client.wait_for_service(timeout_sec=20.0):
            raise RuntimeError(f"service unavailable: {client.srv_name}")
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 40.0
        while time.monotonic() < deadline and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"service timeout: {client.srv_name}")
        return future.result()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--wait", type=float, default=12.0)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = RelocalizationClient()
    try:
        deadline = time.monotonic() + args.wait
        while time.monotonic() < deadline and node.estimate is None:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.estimate is None:
            raise RuntimeError("no live SLAM scan/odom")
        loaded = node.call(node.load_client)
        if not loaded.success:
            raise RuntimeError(f"map load failed: {loaded.message}")
        relocalized = node.call(node.relocalize_client)
        payload = {
            "schema": "S-ROS-FUSION-01-V015-3-RELOCALIZATION-RESULT-001",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "status": (
                "V015_MAP_LOAD_RELOCALIZATION_PASS"
                if relocalized.success
                else "V015_MAP_LOAD_RELOCALIZATION_FAIL"
            ),
            "load_success": loaded.success,
            "load_message": loaded.message,
            "relocalization_success": relocalized.success,
            "relocalization_message": relocalized.message,
        }
        (OUTPUT / "RESULT.json").write_text(
            json.dumps(payload, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        print(json.dumps(payload))
        if not relocalized.success:
            raise SystemExit(2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

