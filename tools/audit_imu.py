#!/usr/bin/env python3
"""Capture finite IMU quality statistics in simulation time."""

from __future__ import annotations

import argparse
import json
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Imu


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v015_imu"


def stamp_seconds(message):
    return float(message.header.stamp.sec) + float(message.header.stamp.nanosec) * 1e-9


class ImuAudit(Node):
    def __init__(self):
        super().__init__("v015_imu_audit")
        self.messages = []
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
        )
        self.create_subscription(Imu, "/sentry/imu", self.messages.append, qos)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=20.0)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = ImuAudit()
    started = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() - started < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if len(node.messages) < 5:
        raise RuntimeError(f"only {len(node.messages)} IMU messages")
    stamps = np.asarray([stamp_seconds(message) for message in node.messages])
    intervals = np.diff(stamps)
    intervals = intervals[intervals > 1e-9]
    accel = np.asarray(
        [
            [
                message.linear_acceleration.x,
                message.linear_acceleration.y,
                message.linear_acceleration.z,
            ]
            for message in node.messages
        ]
    )
    gyro = np.asarray(
        [
            [
                message.angular_velocity.x,
                message.angular_velocity.y,
                message.angular_velocity.z,
            ]
            for message in node.messages
        ]
    )
    orientations = np.asarray(
        [
            [
                message.orientation.x,
                message.orientation.y,
                message.orientation.z,
                message.orientation.w,
            ]
            for message in node.messages
        ]
    )
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-IMU-AUDIT-001",
        "status": "V015_IMU_AUDIT_COMPLETE",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "samples": len(node.messages),
        "wall_duration_s": time.monotonic() - started,
        "simulation_coverage_s": float(stamps[-1] - stamps[0]),
        "wall_rate_hz": len(node.messages) / max(1e-6, time.monotonic() - started),
        "simulation_rate_hz": float(1.0 / np.mean(intervals)),
        "min_interval_s": float(np.min(intervals)),
        "max_interval_s": float(np.max(intervals)),
        "frame_id": node.messages[-1].header.frame_id,
        "linear_acceleration_mean_m_s2": accel.mean(axis=0).tolist(),
        "linear_acceleration_std_m_s2": accel.std(axis=0).tolist(),
        "angular_velocity_mean_rad_s": gyro.mean(axis=0).tolist(),
        "angular_velocity_std_rad_s": gyro.std(axis=0).tolist(),
        "orientation_norm": np.linalg.norm(orientations, axis=1).tolist(),
        "all_finite": bool(
            np.isfinite(accel).all()
            and np.isfinite(gyro).all()
            and np.isfinite(orientations).all()
        ),
        "covariance_present": bool(
            np.any(np.asarray(node.messages[-1].linear_acceleration_covariance))
            or np.any(np.asarray(node.messages[-1].angular_velocity_covariance))
        ),
        "hardware_noise_claim": "NOT_VALIDATED",
        "mount_context": "MID360 internal IMU on yaw1 rigid body",
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()

