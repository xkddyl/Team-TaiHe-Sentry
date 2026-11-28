#!/usr/bin/env python3
"""Measure real headless resource use and ROS sensor rates."""

from __future__ import annotations

import argparse
import csv
import json
import os
import subprocess
import time
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path

import psutil
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2
from std_msgs.msg import String


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/headless_performance"


def stamp(stamp_value):
    return float(stamp_value.sec) + float(stamp_value.nanosec) * 1e-9


def root_ros_memory(root):
    total = 0
    count = 0
    for process in psutil.process_iter(["pid", "cmdline"]):
        try:
            if Path(os.readlink(f"/proc/{process.pid}/cwd")).resolve() != root:
                continue
            command = " ".join(process.info["cmdline"] or [])
            if (
                "sentry_fusion" in command
                or "sentry_slam" in command
                or "v014_watch" in command
            ):
                total += process.memory_info().rss
                count += 1
        except (
            FileNotFoundError,
            PermissionError,
            ProcessLookupError,
            psutil.NoSuchProcess,
            psutil.AccessDenied,
        ):
            continue
    return total, count


class Probe(Node):
    def __init__(self):
        super().__init__(
            "v015_2_performance_probe",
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
            depth=20,
        )
        self.counts = defaultdict(int)
        self.latest_stats = {}
        self.last_clock = None
        self.first_clock = None
        self.last_clock_wall = None
        self.first_clock_wall = None
        subscriptions = (
            (Clock, "/clock", "clock"),
            (PointCloud2, "/sentry/lidar/points", "lidar"),
            (Image, "/sentry/camera/image_raw", "camera"),
            (CameraInfo, "/sentry/camera/camera_info", "camera_info"),
            (Imu, "/sentry/imu", "imu"),
            (JointState, "/sentry/joint_states", "joint"),
            (Odometry, "/sentry/odom", "odom"),
            (Odometry, "/sentry/slam/odom", "slam_odom"),
            (String, "/sentry/fusion/lidar_projection/stats", "fusion"),
            (
                PointCloud2,
                "/sentry/fusion/colored_points",
                "colored_points",
            ),
            (
                Image,
                "/sentry/fusion/lidar_projection/image",
                "projection_image",
            ),
            (
                Image,
                "/sentry/fusion/projection_only/image",
                "projection_only",
            ),
            (
                Image,
                "/sentry/fusion/sparse_depth/image",
                "sparse_depth",
            ),
            (
                Image,
                "/sentry/fusion/sparse_depth/mask",
                "depth_mask",
            ),
        )
        for message_type, topic, key in subscriptions:
            self.create_subscription(
                message_type,
                topic,
                lambda message, name=key: self.on_message(name, message),
                reliable if key in {"joint", "odom", "slam_odom", "fusion"} else best,
            )

    def on_message(self, key, message):
        self.counts[key] += 1
        now = time.monotonic()
        if key == "clock":
            self.last_clock = stamp(message.clock)
            self.last_clock_wall = now
            if self.first_clock is None:
                self.first_clock = self.last_clock
                self.first_clock_wall = now
        elif key == "fusion":
            try:
                self.latest_stats = json.loads(message.data)
            except json.JSONDecodeError:
                pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--label", required=True)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Probe()
    io_before = psutil.disk_io_counters()
    samples = []
    start = time.monotonic()
    next_sample = start
    previous_sample_sim = None
    previous_sample_wall = None
    try:
        while rclpy.ok() and time.monotonic() - start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now < next_sample:
                continue
            next_sample += 1.0
            gpu = subprocess.run(
                [
                    "nvidia-smi",
                    "--query-gpu=memory.used,memory.total,utilization.gpu,temperature.gpu",
                    "--format=csv,noheader,nounits",
                ],
                text=True,
                capture_output=True,
                check=False,
            ).stdout.strip()
            try:
                gpu_mem, _, gpu_util, gpu_temp = [
                    float(value.strip())
                    for value in gpu.split(",")
                ]
            except Exception:
                gpu_mem = gpu_util = gpu_temp = None
            isaac_pid_file = ROOT / "runtime/isaac.pid"
            isaac_rss = None
            if isaac_pid_file.is_file():
                try:
                    isaac_rss = psutil.Process(
                        int(isaac_pid_file.read_text().strip())
                    ).memory_info().rss
                except (ProcessLookupError, ValueError):
                    pass
            ros_rss, ros_count = root_ros_memory(ROOT)
            sim_now = node.last_clock if node.last_clock is not None else 0.0
            sim_elapsed = (
                sim_now - node.first_clock
                if node.first_clock is not None
                else 0.0
            )
            interval_rtf = 0.0
            if (
                previous_sample_sim is not None
                and previous_sample_wall is not None
            ):
                sim_delta = sim_now - previous_sample_sim
                wall_delta = now - previous_sample_wall
                if 0.0 <= sim_delta <= 1.0 and wall_delta > 0.0:
                    interval_rtf = sim_delta / wall_delta
            previous_sample_sim = sim_now
            previous_sample_wall = now
            samples.append(
                {
                    "elapsed_s": now - start,
                    "sim_elapsed_s": sim_elapsed,
                    "rtf": interval_rtf,
                    "gpu_memory_mib": gpu_mem,
                    "gpu_utilization_pct": gpu_util,
                    "gpu_temperature_c": gpu_temp,
                    "system_cpu_pct": psutil.cpu_percent(interval=None),
                    "system_ram_pct": psutil.virtual_memory().percent,
                    "isaac_rss_mib": (
                        isaac_rss / 1024**2 if isaac_rss else None
                    ),
                    "ros_rss_mib": ros_rss / 1024**2,
                    "ros_process_count": ros_count,
                    "camera_count": node.counts["camera"],
                    "lidar_count": node.counts["lidar"],
                    "imu_count": node.counts["imu"],
                    "joint_count": node.counts["joint"],
                    "odom_count": node.counts["odom"],
                    "slam_odom_count": node.counts["slam_odom"],
                    "fusion_count": node.counts["fusion"],
                    "colored_points_count": node.counts[
                        "colored_points"
                    ],
                    "projection_image_count": node.counts[
                        "projection_image"
                    ],
                    "projection_only_count": node.counts[
                        "projection_only"
                    ],
                    "sparse_depth_count": node.counts["sparse_depth"],
                    "depth_mask_count": node.counts["depth_mask"],
                    "fusion_visible_points": node.latest_stats.get(
                        "visible_colored_points"
                    ),
                    "fusion_processing_ms_p50": node.latest_stats.get(
                        "processing_ms_p50"
                    ),
                    "fusion_processing_ms_p95": node.latest_stats.get(
                        "processing_ms_p95"
                    ),
                    "fusion_processing_ms_p99": node.latest_stats.get(
                        "processing_ms_p99"
                    ),
                }
            )
    finally:
        elapsed = time.monotonic() - start
        io_after = psutil.disk_io_counters()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    def values(key):
        return [
            float(row[key])
            for row in samples
            if row.get(key) is not None
        ]

    def summary(key):
        data = values(key)
        return {
            "mean": sum(data) / len(data) if data else None,
            "peak": max(data) if data else None,
        }

    result = {
        "schema": "S-ROS-FUSION-01-V015-3-HEADLESS-PERFORMANCE-001",
        "label": args.label,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "duration_s": elapsed,
        "counts": dict(node.counts),
        "wall_rates_hz": {
            key: value / elapsed for key, value in node.counts.items()
        },
        "gpu_memory_mib": summary("gpu_memory_mib"),
        "gpu_utilization_pct": summary("gpu_utilization_pct"),
        "gpu_temperature_c": summary("gpu_temperature_c"),
        "system_cpu_pct": summary("system_cpu_pct"),
        "system_ram_pct": summary("system_ram_pct"),
        "isaac_rss_mib": summary("isaac_rss_mib"),
        "ros_rss_mib": summary("ros_rss_mib"),
        "rtf": (
            (node.last_clock - node.first_clock)
            / max(node.last_clock_wall - node.first_clock_wall, 1e-9)
            if node.first_clock is not None
            and node.first_clock_wall is not None
            and node.last_clock_wall is not None
            and node.last_clock is not None
            and node.last_clock >= node.first_clock
            and node.last_clock_wall > node.first_clock_wall
            else None
        ),
        "fusion_processing_ms_p50": (
            node.latest_stats.get("processing_ms_p50")
        ),
        "fusion_processing_ms_p95": (
            node.latest_stats.get("processing_ms_p95")
        ),
        "fusion_processing_ms_p99": (
            node.latest_stats.get("processing_ms_p99")
        ),
        "disk_write_mib_s": (
            (io_after.write_bytes - io_before.write_bytes)
            / 1024**2
            / elapsed
        ),
        "memory_growth_mib": (
            samples[-1]["ros_rss_mib"] - samples[0]["ros_rss_mib"]
            if len(samples) >= 2
            else None
        ),
        "samples": samples,
    }
    json_path = OUTPUT / f"{args.label}.json"
    csv_path = OUTPUT / f"{args.label}.csv"
    json_path.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    with csv_path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=samples[0].keys())
        writer.writeheader()
        writer.writerows(samples)
    (OUTPUT / "latest.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "label": args.label,
                "duration_s": elapsed,
                "counts": result["counts"],
                "gpu_utilization": result["gpu_utilization_pct"],
                "rtf": result["rtf"],
            }
        )
    )


if __name__ == "__main__":
    main()
