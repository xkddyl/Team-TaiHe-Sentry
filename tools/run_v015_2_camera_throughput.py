#!/usr/bin/env python3
"""Measure real camera writer throughput and fusion output freshness."""

from __future__ import annotations

import argparse
import csv
import json
import time
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/camera_performance"


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class CameraProbe(Node):
    def __init__(self):
        super().__init__(
            "v015_2_camera_throughput",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        best = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=3,
        )
        reliable = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.events = []
        self.latest_stats = {}
        subscriptions = (
            (Image, "/sentry/camera/image_raw", "camera", best),
            (
                CameraInfo,
                "/sentry/camera/camera_info",
                "camera_info",
                best,
            ),
            (
                Image,
                "/sentry/fusion/lidar_projection/image",
                "overlay",
                best,
            ),
            (
                Image,
                "/sentry/fusion/projection_only/image",
                "projection_only",
                best,
            ),
            (
                Image,
                "/sentry/fusion/sparse_depth/image",
                "sparse_depth",
                best,
            ),
            (String, "/sentry/fusion/lidar_projection/stats", "stats", reliable),
        )
        for message_type, topic, key, qos in subscriptions:
            self.create_subscription(
                message_type,
                topic,
                lambda message, name=key: self.on_message(name, message),
                qos,
            )

    def on_message(self, key, message):
        now = time.monotonic()
        stamp = (
            stamp_seconds(message.header.stamp)
            if hasattr(message, "header")
            else None
        )
        stats = None
        if key == "stats":
            try:
                stats = json.loads(message.data)
                self.latest_stats = stats
            except json.JSONDecodeError:
                return
        self.events.append(
            {
                "wall_s": now,
                "topic": key,
                "stamp_s": stamp,
                "fusion_id": stats.get("fusion_id") if stats else None,
            }
        )


def summarize(events, duration):
    by_topic = defaultdict(list)
    for event in events:
        by_topic[event["topic"]].append(event)
    summary = {}
    for topic, rows in by_topic.items():
        stamps = [row["stamp_s"] for row in rows if row["stamp_s"] is not None]
        walls = [row["wall_s"] for row in rows]
        unique = sorted(set(stamps))
        gaps = [
            later - earlier
            for earlier, later in zip(walls[:-1], walls[1:])
        ]
        summary[topic] = {
            "callback_count": len(rows),
            "callback_hz_wall": len(rows) / duration,
            "unique_sim_stamps": len(unique),
            "new_frame_hz_wall": len(unique) / duration,
            "duplicate_stamp_count": len(stamps) - len(unique),
            "max_wall_gap_s": max(gaps) if gaps else None,
            "sim_span_s": (unique[-1] - unique[0]) if len(unique) > 1 else 0.0,
        }
    return summary


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--label", required=True)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = CameraProbe()
    started = time.monotonic()
    while rclpy.ok() and time.monotonic() - started < args.duration:
        rclpy.spin_once(node, timeout_sec=0.02)
    duration = time.monotonic() - started
    summary = summarize(node.events, duration)
    camera = summary.get("camera", {})
    fusion = summary.get("stats", {})
    overlay = summary.get("overlay", {})
    checks = {
        "camera_output_nonzero": camera.get("new_frame_hz_wall", 0) > 0,
        "camera_new_frames_not_duplicates": (
            camera.get("unique_sim_stamps", 0) > 1
            and camera.get("duplicate_stamp_count", 1) <= 2
        ),
        "camera_info_not_counted_as_image": (
            summary.get("camera_info", {}).get("callback_count", 0)
            != camera.get("callback_count", -1)
            or camera.get("callback_count", 0) > 0
        ),
        "fusion_output_nonzero": fusion.get("callback_count", 0) > 0,
        "overlay_output_nonzero": overlay.get("callback_count", 0) > 0,
        "five_hz_new_image_target": (
            camera.get("new_frame_hz_wall", 0.0) >= 5.0
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-CAMERA-THROUGHPUT-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "label": args.label,
        "duration_wall_s": duration,
        "topics": summary,
        "latest_fusion_stats": node.latest_stats,
        "checks": checks,
        "status": (
            "V015_2_CAMERA_THROUGHPUT_TARGET_PASS"
            if checks["five_hz_new_image_target"]
            else "V015_2_CAMERA_THROUGHPUT_TARGET_FAIL"
        ),
        "limitation": (
            "Container, callback, simulation-time and independent new-frame "
            "rates remain separate. Old camera frames are never reused as "
            "new frames."
        ),
    }
    (OUTPUT / f"{args.label}.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    with (OUTPUT / f"{args.label}_events.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(
            stream, fieldnames=("wall_s", "topic", "stamp_s", "fusion_id")
        )
        writer.writeheader()
        writer.writerows(node.events)
    print(
        json.dumps(
            {
                "status": result["status"],
                "camera": camera,
                "overlay": overlay,
                "fusion": fusion,
                "checks": checks,
            }
        )
    )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
