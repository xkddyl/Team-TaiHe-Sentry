#!/usr/bin/env python3
"""Sweep the real gimbal and record the resulting fusion coverage."""

from __future__ import annotations

import argparse
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Float64, String


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v015_fov"


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


class CoverageNode(Node):
    def __init__(self):
        super().__init__(
            "v015_gimbal_coverage",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        reliable = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        sensor = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.latest_stats = None
        self.latest_stats_stamp = -math.inf
        self.latest_image_stamp = -math.inf
        self.yaw_publisher = self.create_publisher(
            Float64, "/sentry/gimbal_yaw_cmd", reliable
        )
        self.pitch_publisher = self.create_publisher(
            Float64, "/sentry/gimbal_pitch_cmd", reliable
        )
        self.create_subscription(
            String,
            "/sentry/fusion/lidar_projection/stats",
            self.on_stats,
            reliable,
        )
        self.create_subscription(
            Image,
            "/sentry/camera/image_raw",
            self.on_image,
            sensor,
        )

    def on_stats(self, message):
        self.latest_stats = json.loads(message.data)
        self.latest_stats_stamp = time.monotonic()

    def on_image(self, message):
        self.latest_image_stamp = stamp_seconds(message.header.stamp)

    def publish_pose(self, yaw, pitch):
        self.yaw_publisher.publish(Float64(data=float(yaw)))
        self.pitch_publisher.publish(Float64(data=float(pitch)))

    def settle(self, yaw, pitch, minimum_sim_s=2.0, wall_timeout=25.0):
        start_image_stamp = self.latest_image_stamp
        deadline = time.monotonic() + wall_timeout
        samples = []
        while time.monotonic() < deadline:
            self.publish_pose(yaw, pitch)
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.latest_stats is None:
                continue
            samples.append(self.latest_stats)
            if (
                self.latest_image_stamp - start_image_stamp >= minimum_sim_s
                and len(samples) >= 2
            ):
                break
        else:
            raise RuntimeError(
                f"coverage pose did not settle: yaw={yaw}, pitch={pitch}"
            )
        return samples[-1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--quick", action="store_true")
    parser.add_argument("--output", default="COVERAGE.json")
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = CoverageNode()
    records = []
    try:
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline and node.latest_stats is None:
            node.publish_pose(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.latest_stats is None:
            raise RuntimeError("fusion stats unavailable")
        yaw_values = (
            (-1.4, -0.6, 0.6, 1.4)
            if args.quick
            else (-1.4, -1.0, -0.6, -0.2, 0.2, 0.6, 1.0, 1.4)
        )
        pitch_values = (
            (-0.14, 0.0, 0.14)
            if args.quick
            else (-0.14, -0.07, 0.0, 0.07, 0.14)
        )
        for yaw in yaw_values:
            stats = node.settle(yaw, 0.0)
            records.append(
                {
                    "yaw_rad": yaw,
                    "pitch_rad": 0.0,
                    "stats": stats,
                }
            )
            print(
                json.dumps(
                    {
                        "yaw_rad": yaw,
                        "visible_points": stats.get("visible_colored_points"),
                        "projection_ratio": stats.get("projection_ratio"),
                        "tf_failures": stats.get("tf_failures"),
                    }
                ),
                flush=True,
            )
        best = max(
            records,
            key=lambda row: int(
                row["stats"].get("visible_colored_points") or 0
            ),
        )
        for pitch in pitch_values:
            stats = node.settle(float(best["yaw_rad"]), pitch)
            records.append(
                {
                    "yaw_rad": float(best["yaw_rad"]),
                    "pitch_rad": pitch,
                    "stats": stats,
                }
            )
            print(
                json.dumps(
                    {
                        "yaw_rad": best["yaw_rad"],
                        "pitch_rad": pitch,
                        "visible_points": stats.get("visible_colored_points"),
                        "projection_ratio": stats.get("projection_ratio"),
                        "tf_failures": stats.get("tf_failures"),
                    }
                ),
                flush=True,
            )
        node.publish_pose(0.0, 0.0)
        node.settle(0.0, 0.0)
        best_overall = max(
            records,
            key=lambda row: int(
                row["stats"].get("visible_colored_points") or 0
            ),
        )
        result = {
            "schema": "S-ROS-FUSION-01-V015-3-GIMBAL-COVERAGE-001",
            "status": "V015_GIMBAL_COVERAGE_SWEEP_COMPLETE",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "records": records,
            "best": best_overall,
            "note": (
                "Measured with the authored sensor mounts and real RTX data; "
                "no field of view was artificially widened."
            ),
            "final_command": {"yaw_rad": 0.0, "pitch_rad": 0.0},
        }
        (OUTPUT / args.output).write_text(
            json.dumps(result, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        print(
            json.dumps(
                {
                    "status": result["status"],
                    "best_yaw_rad": best_overall["yaw_rad"],
                    "best_pitch_rad": best_overall["pitch_rad"],
                    "best_visible_points": best_overall["stats"].get(
                        "visible_colored_points"
                    ),
                }
            )
        )
    finally:
        node.publish_pose(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
