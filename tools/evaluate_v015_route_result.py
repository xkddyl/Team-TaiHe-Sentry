#!/usr/bin/env python3
"""Evaluate SLAM trajectory collected by the V015 mapping-route runner."""

from __future__ import annotations

import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
ROUTE = ROOT / "runs/v015_route/RESULT.json"
OUTPUT = ROOT / "evaluation"


def matrix(position, quaternion):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    result[:3, 3] = position
    return result


def angle_difference(left, right):
    return math.atan2(math.sin(left - right), math.cos(left - right))


def main():
    route = json.loads(ROUTE.read_text(encoding="utf-8"))
    samples = route["trajectory_samples"]
    samples = [
        row
        for row in samples
        if abs(float(row["slam_stamp_s"]) - float(row["sim_s"])) <= 0.25
    ]
    if len(samples) < 20:
        raise RuntimeError(f"only {len(samples)} matched trajectory samples")
    estimated = np.asarray(
        [row["slam_position"] for row in samples], dtype=float
    )
    truth = np.asarray([row["truth_position"] for row in samples], dtype=float)
    estimated_mean = estimated.mean(axis=0)
    truth_mean = truth.mean(axis=0)
    estimated_zero = estimated - estimated_mean
    truth_zero = truth - truth_mean
    covariance = estimated_zero.T @ truth_zero / len(samples)
    u, singular, vt = np.linalg.svd(covariance)
    correction = np.eye(3)
    if np.linalg.det(vt.T @ u.T) < 0:
        correction[-1, -1] = -1
    rotation = vt.T @ correction @ u.T
    translation = truth_mean - rotation @ estimated_mean
    aligned = estimated @ rotation.T + translation
    errors = np.linalg.norm(aligned - truth, axis=1)
    heading_errors = []
    rpe_translation = []
    rpe_rotation = []
    for index in range(1, len(samples)):
        estimated_delta = aligned[index] - aligned[index - 1]
        truth_delta = truth[index] - truth[index - 1]
        delta_position = estimated_delta - truth_delta
        rpe_translation.append(float(np.linalg.norm(delta_position[:2])))
        if (
            np.linalg.norm(estimated_delta[:2]) > 0.003
            and np.linalg.norm(truth_delta[:2]) > 0.003
        ):
            estimated_heading = math.atan2(
                estimated_delta[1], estimated_delta[0]
            )
            truth_heading = math.atan2(truth_delta[1], truth_delta[0])
            error = angle_difference(estimated_heading, truth_heading)
            heading_errors.append(abs(error))
            rpe_rotation.append(abs(error))
    phase_heading_errors = []
    for phase in route["phases"]:
        phase_samples = phase.get("trajectory_samples", [])
        if not phase_samples:
            continue
        phase_estimates = np.asarray(
            [row["slam_position"] for row in phase_samples], dtype=float
        ) @ rotation.T + translation
        phase_truth = np.asarray(
            [row["truth_position"] for row in phase_samples], dtype=float
        )
        estimate_delta = phase_estimates[-1, :2] - phase_estimates[0, :2]
        truth_delta = phase_truth[-1, :2] - phase_truth[0, :2]
        path = float(np.linalg.norm(truth_delta))
        if path < 0.05:
            continue
        phase_heading_errors.append(
            {
                "phase": phase["name"],
                "path_m": path,
                "heading_error_deg": abs(
                    math.degrees(
                        angle_difference(
                            math.atan2(estimate_delta[1], estimate_delta[0]),
                            math.atan2(truth_delta[1], truth_delta[0]),
                        )
                    )
                ),
            }
        )
    weighted_heading = (
        sum(row["path_m"] * row["heading_error_deg"] for row in phase_heading_errors)
        / sum(row["path_m"] for row in phase_heading_errors)
        if phase_heading_errors
        else 180.0
    )
    estimated_length = float(
        np.sum(np.linalg.norm(np.diff(estimated[:, :2], axis=0), axis=1))
    )
    truth_length = float(
        np.sum(np.linalg.norm(np.diff(truth[:, :2], axis=0), axis=1))
    )
    closure_error = float(
        np.linalg.norm((aligned[-1] - aligned[0]) - (truth[-1] - truth[0]))
    )
    ate_rmse = float(np.sqrt(np.mean(errors**2)))
    mean_heading_deg = math.degrees(float(np.mean(heading_errors)))
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-ROUTE-EVALUATION-001",
        "status": (
            "V015_TRAJECTORY_TARGET_PASS"
            if ate_rmse <= 0.15
            and weighted_heading <= 3.0
            and closure_error <= 0.20
            and len(samples) / max(1, len(route["trajectory_samples"])) >= 0.95
            else "V015_TRAJECTORY_TARGET_FAIL"
        ),
        "route_status": route["status"],
        "samples": len(samples),
        "source_samples": len(route["trajectory_samples"]),
        "time_match_coverage": len(samples)
        / max(1, len(route["trajectory_samples"])),
        "ate_rmse_m": ate_rmse,
        "ate_mean_m": float(np.mean(errors)),
        "ate_p95_m": float(np.percentile(errors, 95)),
        "ate_max_m": float(np.max(errors)),
        "mean_heading_error_deg": mean_heading_deg,
        "displacement_weighted_heading_error_deg": weighted_heading,
        "phase_heading_errors": phase_heading_errors,
        "rpe_translation_rmse_m": float(
            np.sqrt(np.mean(np.square(rpe_translation)))
        ),
        "rpe_planar_heading_rmse_rad": float(
            np.sqrt(np.mean(np.square(rpe_rotation)))
        ),
        "closure_error_m": closure_error,
        "estimated_length_m": estimated_length,
        "ground_truth_length_m": truth_length,
        "alignment": {
            "rigid_no_scale": True,
            "rotation": rotation.tolist(),
            "translation_m": translation.tolist(),
            "scale_diagnostic": float(
                np.trace(np.diag(singular) @ correction)
                / np.sum(estimated_zero**2) * len(samples)
            ),
        },
    }
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    estimated_tum = "\n".join(
        f"{row['sim_s']:.9f} {pose[0]:.9f} {pose[1]:.9f} {pose[2]:.9f} "
        + " ".join(
            f"{value:.9f}"
            for value in Rotation.from_quat(
                row["slam_quaternion_xyzw"]
            ).as_quat()
        )
        for row, pose in zip(samples, estimated, strict=True)
    ) + "\n"
    truth_tum = "\n".join(
        f"{row['sim_s']:.9f} {pose[0]:.9f} {pose[1]:.9f} {pose[2]:.9f} "
        + " ".join(
            f"{value:.9f}"
            for value in Rotation.from_quat(
                row["truth_quaternion_xyzw"]
            ).as_quat()
        )
        for row, pose in zip(samples, truth, strict=True)
    ) + "\n"
    (OUTPUT / "trajectory_estimated.tum").write_text(
        estimated_tum, encoding="utf-8"
    )
    (OUTPUT / "trajectory_ground_truth.tum").write_text(
        truth_tum, encoding="utf-8"
    )
    plt.figure(figsize=(8, 6))
    plt.plot(truth[:, 0], truth[:, 1], label="Ground Truth", linewidth=2)
    plt.plot(aligned[:, 0], aligned[:, 1], label="V015 aligned", linewidth=1.5)
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.savefig(OUTPUT / "trajectory_comparison.png", dpi=160)
    plt.close()
    plt.figure()
    plt.plot(errors)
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
    print(json.dumps(result))


if __name__ == "__main__":
    main()

