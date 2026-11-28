#!/usr/bin/env python3
"""Record V015 estimated and Ground Truth trajectories and compute ATE/RPE."""

from __future__ import annotations

import argparse
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "evaluation"


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def matrix(position, orientation):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(
        [orientation.x, orientation.y, orientation.z, orientation.w]
    ).as_matrix()
    result[:3, 3] = [position.x, position.y, position.z]
    return result


class EvaluationNode(Node):
    def __init__(self):
        super().__init__("v015_evaluation")
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
        )
        self.estimated = []
        self.truth = []
        self.create_subscription(
            Odometry,
            "/sentry/slam/odom",
            lambda message: self.estimated.append(
                (
                    stamp_seconds(message.header.stamp),
                    matrix(
                        message.pose.pose.position,
                        message.pose.pose.orientation,
                    ),
                )
            ),
            qos,
        )
        self.create_subscription(
            Odometry,
            "/sentry/ground_truth/odom",
            lambda message: self.truth.append(
                (
                    stamp_seconds(message.header.stamp),
                    matrix(
                        message.pose.pose.position,
                        message.pose.pose.orientation,
                    ),
                )
            ),
            qos,
        )


def match_trajectories(estimated, truth, max_delta=0.12):
    truth_times = np.asarray([row[0] for row in truth])
    matches = []
    for stamp, pose in estimated:
        index = int(np.searchsorted(truth_times, stamp))
        candidates = []
        for candidate in (index - 1, index):
            if 0 <= candidate < len(truth):
                candidates.append(
                    (abs(truth_times[candidate] - stamp), candidate)
                )
        if not candidates:
            continue
        delta, selected = min(candidates)
        if delta <= max_delta:
            matches.append((stamp, pose, truth[selected][1], delta))
    return matches


def rigid_alignment(source, target):
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    source_zero = source - source_center
    target_zero = target - target_center
    covariance = source_zero.T @ target_zero / len(source)
    u, singular, vt = np.linalg.svd(covariance)
    correction = np.eye(3)
    if np.linalg.det(vt.T @ u.T) < 0:
        correction[-1, -1] = -1
    rotation = vt.T @ correction @ u.T
    translation = target_center - rotation @ source_center
    variance = np.sum(source_zero**2) / len(source)
    scale = float(np.trace(np.diag(singular) @ correction) / variance)
    return rotation, translation, scale


def tum_rows(rows):
    return "\n".join(
        f"{stamp:.9f} {pose[0,3]:.9f} {pose[1,3]:.9f} {pose[2,3]:.9f} "
        + " ".join(f"{value:.9f}" for value in Rotation.from_matrix(
            pose[:3, :3]
        ).as_quat())
        for stamp, pose in rows
    ) + "\n"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--max-delta", type=float, default=0.12)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = EvaluationNode()
    start_wall = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() - start_wall < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    matches = match_trajectories(
        node.estimated, node.truth, args.max_delta
    )
    if len(matches) < 10:
        raise RuntimeError(
            f"only {len(matches)} time-matched estimates"
        )
    estimated_positions = np.asarray([row[1][:3, 3] for row in matches])
    truth_positions = np.asarray([row[2][:3, 3] for row in matches])
    rotation, translation, scale = rigid_alignment(
        estimated_positions, truth_positions
    )
    aligned_positions = estimated_positions @ rotation.T + translation
    errors = np.linalg.norm(aligned_positions - truth_positions, axis=1)
    ate = {
        "rmse_m": float(np.sqrt(np.mean(errors**2))),
        "mean_m": float(np.mean(errors)),
        "p95_m": float(np.percentile(errors, 95)),
        "max_m": float(np.max(errors)),
        "samples": len(matches),
        "time_match_max_delta_s": args.max_delta,
        "alignment_scale_diagnostic_only": scale,
        "alignment_scale_applied": False,
    }
    rpe_translation = []
    rpe_rotation = []
    for previous, current in zip(matches[:-1], matches[1:]):
        dt_estimate = np.linalg.inv(previous[1]) @ current[1]
        dt_truth = np.linalg.inv(previous[2]) @ current[2]
        delta = np.linalg.inv(dt_truth) @ dt_estimate
        rpe_translation.append(float(np.linalg.norm(delta[:3, 3])))
        rpe_rotation.append(
            float(
                np.linalg.norm(
                    Rotation.from_matrix(delta[:3, :3]).as_rotvec()
                )
            )
        )
    rpe = {
        "translation_rmse_m": float(
            np.sqrt(np.mean(np.square(rpe_translation)))
        ),
        "rotation_rmse_rad": float(
            np.sqrt(np.mean(np.square(rpe_rotation)))
        ),
        "samples": len(rpe_translation),
    }
    estimated_rows = [(row[0], row[1]) for row in matches]
    truth_rows = [(row[0], row[2]) for row in matches]
    (OUTPUT / "trajectory_estimated.tum").write_text(
        tum_rows(estimated_rows), encoding="utf-8"
    )
    (OUTPUT / "trajectory_ground_truth.tum").write_text(
        tum_rows(truth_rows), encoding="utf-8"
    )
    plt.figure(figsize=(8, 6))
    plt.plot(
        truth_positions[:, 0],
        truth_positions[:, 1],
        label="Ground Truth",
        linewidth=2,
    )
    plt.plot(
        aligned_positions[:, 0],
        aligned_positions[:, 1],
        label="SLAM aligned",
        linewidth=1.5,
    )
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.title("V015 Trajectory Comparison")
    plt.savefig(OUTPUT / "trajectory_comparison.png", dpi=160)
    plt.close()
    plt.figure()
    plt.plot(errors)
    plt.xlabel("Matched sample")
    plt.ylabel("ATE position error (m)")
    plt.grid(True)
    plt.savefig(OUTPUT / "ate_curve.png", dpi=160)
    plt.close()
    plt.figure()
    plt.plot(rpe_translation, label="translation")
    plt.plot(rpe_rotation, label="rotation")
    plt.legend()
    plt.grid(True)
    plt.savefig(OUTPUT / "rpe_curve.png", dpi=160)
    plt.close()
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-TRAJECTORY-EVALUATION-001",
        "status": "V015_TRAJECTORY_EVALUATION_COMPLETE",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "estimated_samples": len(node.estimated),
        "ground_truth_samples": len(node.truth),
        "matched_samples": len(matches),
        "match_coverage": len(matches) / max(1, len(node.estimated)),
        "ate": ate,
        "rpe": rpe,
        "alignment": {
            "rigid_no_scale": True,
            "rotation": rotation.tolist(),
            "translation_m": translation.tolist(),
        },
        "trajectory_length_estimated_m": float(
            np.sum(np.linalg.norm(np.diff(estimated_positions, axis=0), axis=1))
        ),
        "trajectory_length_ground_truth_m": float(
            np.sum(np.linalg.norm(np.diff(truth_positions, axis=0), axis=1))
        ),
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()

