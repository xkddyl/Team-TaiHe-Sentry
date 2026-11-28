#!/usr/bin/env python3
"""Sample V014-2 full-sensor runtime performance."""

from __future__ import annotations

import argparse
import json
import subprocess
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, JointState, PointCloud2
from tf2_msgs.msg import TFMessage


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/v014_3v3_performance"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=30.0)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=None)
    node = rclpy.create_node(
        "v014_3v3_performance",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    counts = Counter()
    best_effort = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=5,
    )
    reliable = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=5,
    )
    for message_type, topic, name, qos in (
        (Clock, CONFIG["ros2"]["clock_topic"], "clock", best_effort),
        (
            JointState,
            CONFIG["ros2"]["joint_states_topic"],
            "joint_states",
            reliable,
        ),
        (
            Image,
            CONFIG["ros2"]["image_topic"],
            "camera",
            best_effort,
        ),
        (
            PointCloud2,
            CONFIG["ros2"]["lidar_topic"],
            "lidar",
            best_effort,
        ),
        (Imu, CONFIG["ros2"]["imu_topic"], "imu", best_effort),
        (
            PointCloud2,
            CONFIG["ros2"]["colored_points_topic"],
            "colored_points",
            reliable,
        ),
        (
            Image,
            "/sentry/fusion/lidar_projection/image",
            "projection_image",
            reliable,
        ),
        (TFMessage, CONFIG["ros2"]["tf_topic"], "tf", reliable),
    ):
        node.create_subscription(
            message_type,
            topic,
            lambda _message, name=name: counts.update([name]),
            qos,
        )
    isaac_pid_file = ROOT / "runtime/isaac.pid"
    isaac_pid = int(isaac_pid_file.read_text().strip())
    samples = []
    started = time.monotonic()
    next_sample = started
    while time.monotonic() - started < args.duration:
        rclpy.spin_once(node, timeout_sec=0.02)
        now = time.monotonic()
        if now >= next_sample:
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
            process = subprocess.run(
                [
                    "ps",
                    "-p",
                    str(isaac_pid),
                    "-o",
                    "%cpu=,rss=",
                ],
                text=True,
                capture_output=True,
                check=False,
            ).stdout.strip()
            cpu_percent, rss_kib = (
                [float(value) for value in process.split()]
                if process
                else [None, None]
            )
            meminfo = Path("/proc/meminfo").read_text()
            samples.append(
                {
                    "elapsed_s": now - started,
                    "gpu": gpu,
                    "isaac_cpu_percent": cpu_percent,
                    "isaac_rss_mib": rss_kib / 1024.0,
                    "meminfo": {
                        line.split(":")[0]: line.split(":")[1].strip()
                        for line in meminfo.splitlines()
                        if line.startswith(("MemTotal:", "MemAvailable:"))
                    },
                }
            )
            next_sample += 2.0
    elapsed = time.monotonic() - started
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-PERFORMANCE-001",
        "status": "V014_2_FULL_SENSOR_PERFORMANCE_SAMPLED",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "duration_s": elapsed,
        "topic_counts": dict(counts),
        "topic_rates_hz": {
            key: value / elapsed for key, value in counts.items()
        },
        "gpu_peak_memory_mib": max(
            (int(item["gpu"].split(",")[0]) for item in samples if item["gpu"]),
            default=None,
        ),
        "gpu_memory_total_mib": 8188,
        "isaac_rss_peak_mib": max(
            (
                item["isaac_rss_mib"]
                for item in samples
                if item["isaac_rss_mib"] is not None
            ),
            default=None,
        ),
        "samples": samples,
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    node.destroy_node()
    rclpy.shutdown()
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
