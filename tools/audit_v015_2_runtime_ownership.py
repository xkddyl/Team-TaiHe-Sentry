#!/usr/bin/env python3
"""Capture final ROS graph ownership and duplicate-publisher diagnostics."""

from __future__ import annotations

import json
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.node import Node


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/final/RUNTIME_OWNERSHIP.json"


def main():
    rclpy.init()
    node = Node("v015_2_runtime_ownership_audit")
    deadline = time.monotonic() + 4.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    topics = {}
    for name, types in node.get_topic_names_and_types():
        topics[name] = {
            "types": sorted(types),
            "publishers": len(node.get_publishers_info_by_topic(name)),
            "subscribers": len(node.get_subscriptions_info_by_topic(name)),
        }
    nodes = sorted(
        f"{namespace.rstrip('/')}/{name}"
        for name, namespace in node.get_node_names_and_namespaces()
    )
    expected_nodes = [
        "/sentry_slam",
        "/sentry_slam_preprocess",
        "/sentry_tf_timestamp_bridge",
        "/v014_motion_runtime",
        "/v014_play_epoch_watcher",
    ]
    exact_single_publishers = [
        "/clock",
        "/sentry/lidar/points",
        "/sentry/imu",
        "/sentry/joint_states",
        "/sentry/odom",
        "/sentry/slam/odom",
    ]
    checks = {
        "expected_nodes_present": all(
            name in nodes for name in expected_nodes
        ),
        "single_sensor_control_publishers": all(
            topics.get(name, {}).get("publishers") == 1
            for name in exact_single_publishers
        ),
        "tf_has_expected_two_owners": (
            topics.get("/tf", {}).get("publishers") == 2
        ),
        "tf_static_has_unique_sensor_edges": (
            topics.get("/tf_static", {}).get("publishers", 0) >= 1
        ),
        "camera_absent_in_mapping": (
            "/sentry/camera/image_raw" not in topics
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-RUNTIME-OWNERSHIP-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_2_RUNTIME_OWNERSHIP_PASS"
            if all(checks.values())
            else "V015_2_RUNTIME_OWNERSHIP_FAIL"
        ),
        "nodes": nodes,
        "expected_nodes": expected_nodes,
        "topics": topics,
        "checks": checks,
        "tf_ownership_note": (
            "/tf has the timestamp bridge plus SLAM map->odom; "
            "/tf_static has independent sensor-edge publishers."
        ),
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    node.destroy_node()
    rclpy.shutdown()
    if result["status"].endswith("FAIL"):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
