#!/usr/bin/env python3
"""Evaluate identical pre/post pose-graph keyframes against synchronized GT."""

from __future__ import annotations

import csv
import json
import math
from datetime import datetime, timezone
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / "maps/rmul2027_3v3_v015_3"
OUTPUT = ROOT / "runs/pose_graph_truth_eval"
TRAJECTORY = (
    ROOT
    / "baseline_v015_2/receipts/FULL_FIELD_MAPPING_TRAJECTORY.csv"
)


def yaw(matrix):
    return math.atan2(float(matrix[1, 0]), float(matrix[0, 0]))


def se2_relative(left, right):
    inverse = np.eye(4)
    inverse[:2, :2] = left[:2, :2].T
    inverse[:2, 3] = -inverse[:2, :2] @ left[:2, 3]
    relative = inverse @ right
    return np.array(
        [relative[0, 3], relative[1, 3], yaw(relative)]
    )


def rigid_align_2d(estimated, truth):
    estimated_center = estimated.mean(axis=0)
    truth_center = truth.mean(axis=0)
    left = estimated - estimated_center
    right = truth - truth_center
    angle = math.atan2(
        float(np.sum(left[:, 0] * right[:, 1] - left[:, 1] * right[:, 0])),
        float(np.sum(left[:, 0] * right[:, 0] + left[:, 1] * right[:, 1])),
    )
    rotation = np.array(
        [
            [math.cos(angle), -math.sin(angle)],
            [math.sin(angle), math.cos(angle)],
        ]
    )
    translation = truth_center - rotation @ estimated_center
    return rotation, translation, angle


def load_truth():
    rows = []
    with TRAJECTORY.open(encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            position = np.array(
                [
                    float(row["truth_x"]),
                    float(row["truth_y"]),
                ]
            )
            quaternion = [
                float(row["truth_qx"]),
                float(row["truth_qy"]),
                float(row["truth_qz"]),
                float(row["truth_qw"]),
            ]
            rows.append(
                {
                    "sim_s": float(row["sim_s"]),
                    "position": position,
                    "yaw": Rotation.from_quat(quaternion).as_euler(
                        "xyz"
                    )[2],
                }
            )
    return sorted(rows, key=lambda row: row["sim_s"])


def interpolate_truth(rows, target):
    times = np.asarray([row["sim_s"] for row in rows])
    index = int(np.searchsorted(times, target))
    if index <= 0:
        left = right = rows[0]
        alpha = 0.0
    elif index >= len(rows):
        left = right = rows[-1]
        alpha = 0.0
    else:
        left = rows[index - 1]
        right = rows[index]
        span = right["sim_s"] - left["sim_s"]
        alpha = (target - left["sim_s"]) / span if span > 0 else 0.0
    position = (
        (1.0 - alpha) * left["position"]
        + alpha * right["position"]
    )
    left_yaw = float(left["yaw"])
    right_yaw = float(right["yaw"])
    delta = math.atan2(
        math.sin(right_yaw - left_yaw),
        math.cos(right_yaw - left_yaw),
    )
    return (
        position,
        left_yaw + alpha * delta,
        abs(right["sim_s"] - left["sim_s"]),
        [left["sim_s"], right["sim_s"]],
    )


def trajectory_metrics(poses, truth_xy):
    estimated = np.asarray([row[:3, 3] for row in poses])
    estimated_xy = estimated[:, :2]
    rotation, translation, angle = rigid_align_2d(
        estimated_xy, truth_xy
    )
    aligned = estimated_xy @ rotation.T + translation
    errors = np.linalg.norm(aligned - truth_xy, axis=1)
    return {
        "alignment_rotation_rad": angle,
        "alignment_translation_m": translation.tolist(),
        "ate_rmse_m": float(np.sqrt(np.mean(errors**2))),
        "ate_mean_m": float(np.mean(errors)),
        "ate_p95_m": float(np.percentile(errors, 95)),
        "ate_max_m": float(np.max(errors)),
        "aligned_xy": aligned,
    }


def rpe_metrics(poses, truth_xy, truth_yaw):
    translation_errors = []
    rotation_errors = []
    for index in range(len(poses) - 1):
        est_delta = se2_relative(poses[index], poses[index + 1])
        truth_matrix = np.eye(4)
        truth_matrix[:2, :2] = [
            [math.cos(truth_yaw[index]), -math.sin(truth_yaw[index])],
            [math.sin(truth_yaw[index]), math.cos(truth_yaw[index])],
        ]
        truth_matrix[:2, 3] = truth_xy[index]
        truth_next = np.eye(4)
        truth_next[:2, :2] = [
            [math.cos(truth_yaw[index + 1]), -math.sin(truth_yaw[index + 1])],
            [math.sin(truth_yaw[index + 1]), math.cos(truth_yaw[index + 1])],
        ]
        truth_next[:2, 3] = truth_xy[index + 1]
        gt_delta = se2_relative(truth_matrix, truth_next)
        translation_errors.append(
            float(np.linalg.norm(est_delta[:2] - gt_delta[:2]))
        )
        rotation_errors.append(
            abs(
                math.atan2(
                    math.sin(est_delta[2] - gt_delta[2]),
                    math.cos(est_delta[2] - gt_delta[2]),
                )
            )
        )
    return {
        "translation_rmse_m": float(
            np.sqrt(np.mean(np.square(translation_errors)))
        ),
        "translation_p95_m": float(
            np.percentile(translation_errors, 95)
        ),
        "translation_max_m": float(np.max(translation_errors)),
        "rotation_rmse_rad": float(
            np.sqrt(np.mean(np.square(rotation_errors)))
        ),
        "rotation_p95_rad": float(
            np.percentile(rotation_errors, 95)
        ),
        "rotation_max_rad": float(np.max(rotation_errors)),
    }


def edge_residual_sq(edges, poses):
    total = 0.0
    rows = []
    for edge in edges:
        source = poses[int(edge["source"])]
        target = poses[int(edge["target"])]
        estimate = se2_relative(source, target)
        measurement = np.asarray(edge["measurement"], dtype=float)
        residual = estimate - measurement
        residual[2] = math.atan2(
            math.sin(residual[2]), math.cos(residual[2])
        )
        weighted = float(edge.get("weight", 1.0)) * float(
            residual @ residual
        )
        total += weighted
        rows.append(
            {
                "source": int(edge["source"]),
                "target": int(edge["target"]),
                "type": edge["type"],
                "weighted_squared_error": weighted,
            }
        )
    return total, rows


def map_geometry_metrics(scans, pre, post, pre_align, post_align):
    def world_cloud(poses, alignment):
        rotation, translation = alignment
        clouds = []
        for scan, pose in zip(scans, poses, strict=True):
            local = np.asarray(scan) @ pose[:3, :3].T + pose[:3, 3]
            local[:, :2] = local[:, :2] @ rotation.T + translation
            clouds.append(local)
        cloud = np.vstack(clouds)
        return cloud[
            np.isfinite(cloud).all(axis=1)
            & (cloud[:, 2] >= -0.2)
            & (cloud[:, 2] <= 2.0)
        ]

    pre_cloud = world_cloud(pre, pre_align)
    post_cloud = world_cloud(post, post_align)
    tree_pre = cKDTree(pre_cloud)
    tree_post = cKDTree(post_cloud)
    distances = np.concatenate(
        (
            tree_post.query(pre_cloud, k=1)[0],
            tree_pre.query(post_cloud, k=1)[0],
        )
    )
    return {
        "pre_points": len(pre_cloud),
        "post_points": len(post_cloud),
        "symmetric_nearest_neighbor_rmse_m": float(
            np.sqrt(np.mean(np.square(distances)))
        ),
        "symmetric_nearest_neighbor_p95_m": float(
            np.percentile(distances, 95)
        ),
        "symmetric_nearest_neighbor_max_m": float(np.max(distances)),
        "note": (
            "Pre/post clouds use the same keyframe scans and independent GT "
            "SE(2) alignment. This measures map geometry change, not absolute "
            "CAD-to-scan error."
        ),
    }


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    keyframes = json.loads(
        (MAP / "keyframes/keyframes.json").read_text(encoding="utf-8")
    )
    scans = np.load(
        MAP / "keyframes/keyframe_scans.npz", allow_pickle=True
    )["scans"]
    graph = json.loads(
        (MAP / "pose_graph.json").read_text(encoding="utf-8")
    )
    post_all = [np.asarray(row, dtype=float) for row in graph["poses"]]
    pre_all = [
        np.asarray(row["pose"], dtype=float) for row in keyframes
    ]
    updates = graph["optimizations"][-1]["updates"]
    indices = []
    pre = []
    post = []
    sync_truth_xy = []
    sync_truth_yaw = []
    sync_rows = []
    truth_rows = load_truth()
    for row in updates:
        index = int(row["keyframe"])
        stamp = float(keyframes[index]["stamp_s"])
        position, truth_yaw, bracket, bracket_times = interpolate_truth(
            truth_rows, stamp
        )
        indices.append(index)
        pre.append(np.asarray(row["before_pose"], dtype=float))
        post.append(np.asarray(row["after_pose"], dtype=float))
        pre_all[index] = pre[-1]
        sync_truth_xy.append(position)
        sync_truth_yaw.append(truth_yaw)
        sync_rows.append(
            {
                "keyframe": index,
                "stamp_s": stamp,
                "truth_x": float(position[0]),
                "truth_y": float(position[1]),
                "truth_yaw_rad": float(truth_yaw),
                "truth_bracket_span_s": bracket,
                "truth_bracket": bracket_times,
            }
        )
    truth_xy = np.asarray(sync_truth_xy)
    truth_yaw = np.asarray(sync_truth_yaw)
    pre_metrics = trajectory_metrics(pre, truth_xy)
    post_metrics = trajectory_metrics(post, truth_xy)
    pre_align = (
        np.array(
            [
                [
                    math.cos(pre_metrics["alignment_rotation_rad"]),
                    -math.sin(pre_metrics["alignment_rotation_rad"]),
                ],
                [
                    math.sin(pre_metrics["alignment_rotation_rad"]),
                    math.cos(pre_metrics["alignment_rotation_rad"]),
                ],
            ]
        ),
        np.asarray(pre_metrics["alignment_translation_m"]),
    )
    post_align = (
        np.array(
            [
                [
                    math.cos(post_metrics["alignment_rotation_rad"]),
                    -math.sin(post_metrics["alignment_rotation_rad"]),
                ],
                [
                    math.sin(post_metrics["alignment_rotation_rad"]),
                    math.cos(post_metrics["alignment_rotation_rad"]),
                ],
            ]
        ),
        np.asarray(post_metrics["alignment_translation_m"]),
    )
    pre_rpe = rpe_metrics(pre, truth_xy, truth_yaw)
    post_rpe = rpe_metrics(post, truth_xy, truth_yaw)
    pre_cost, pre_edges = edge_residual_sq(graph["edges"], pre_all)
    post_cost, post_edges = edge_residual_sq(graph["edges"], post_all)
    map_geometry = map_geometry_metrics(
        [scans[index] for index in indices],
        pre,
        post,
        pre_align,
        post_align,
    )
    with (OUTPUT / "KEYFRAME_SYNCHRONIZED_GT.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(stream, fieldnames=sync_rows[0].keys())
        writer.writeheader()
        writer.writerows(sync_rows)
    with (OUTPUT / "POSE_BEFORE_AFTER.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "keyframe",
                "stamp_s",
                "pre_x",
                "pre_y",
                "pre_yaw",
                "post_x",
                "post_y",
                "post_yaw",
                "truth_x",
                "truth_y",
                "truth_yaw",
            ]
        )
        for index, stamp, before, after, truth, tyaw in zip(
            indices,
            [row["stamp_s"] for row in sync_rows],
            pre,
            post,
            truth_xy,
            truth_yaw,
            strict=True,
        ):
            writer.writerow(
                [
                    index,
                    stamp,
                    before[0, 3],
                    before[1, 3],
                    yaw(before),
                    after[0, 3],
                    after[1, 3],
                    yaw(after),
                    truth[0],
                    truth[1],
                    tyaw,
                ]
            )
    plt.figure(figsize=(9, 7))
    plt.plot(truth_xy[:, 0], truth_xy[:, 1], label="Ground Truth", linewidth=2)
    plt.plot(
        pre_metrics["aligned_xy"][:, 0],
        pre_metrics["aligned_xy"][:, 1],
        label="Before optimization",
        linewidth=1.5,
    )
    plt.plot(
        post_metrics["aligned_xy"][:, 0],
        post_metrics["aligned_xy"][:, 1],
        label="After optimization",
        linewidth=1.5,
    )
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.savefig(OUTPUT / "PRE_POST_GROUND_TRUTH.png", dpi=160)
    plt.close()
    checks = {
        "same_keyframes_evaluated": len(indices) == len(pre) == len(post),
        "ground_truth_synchronized": all(
            row["truth_bracket_span_s"] <= 1.0 for row in sync_rows
        ),
        "historical_poses_changed": bool(
            max(
                np.linalg.norm(before[:2, 3] - after[:2, 3])
                for before, after in zip(pre, post, strict=True)
            )
            > 0.0
        ),
        "ate_computed_before_and_after": (
            pre_metrics["ate_rmse_m"] is not None
            and post_metrics["ate_rmse_m"] is not None
        ),
        "ground_truth_not_used_as_constraint": all(
            edge.get("ground_truth_used") is False
            for edge in graph["edges"]
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-POSE-GRAPH-GT-EVAL-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_3_POSE_GRAPH_PRE_POST_GT_PASS"
            if all(checks.values())
            else "V015_3_POSE_GRAPH_PRE_POST_GT_FAIL"
        ),
        "keyframe_count": len(indices),
        "ground_truth_sync": {
            "maximum_interpolation_bracket_s": max(
                row["truth_bracket_span_s"] for row in sync_rows
            ),
            "keyframes_over_0p25s": int(
                sum(
                    row["truth_bracket_span_s"] > 0.25
                    for row in sync_rows
                )
            ),
            "method": "linear position and shortest-arc yaw interpolation "
            "between adjacent independent Ground Truth samples",
        },
        "before": {
            "ate_rmse_m": pre_metrics["ate_rmse_m"],
            "ate_p95_m": pre_metrics["ate_p95_m"],
            "ate_max_m": pre_metrics["ate_max_m"],
            **pre_rpe,
            "graph_cost": pre_cost,
        },
        "after": {
            "ate_rmse_m": post_metrics["ate_rmse_m"],
            "ate_p95_m": post_metrics["ate_p95_m"],
            "ate_max_m": post_metrics["ate_max_m"],
            **post_rpe,
            "graph_cost": post_cost,
        },
        "delta": {
            "ate_rmse_m": (
                post_metrics["ate_rmse_m"]
                - pre_metrics["ate_rmse_m"]
            ),
            "rpe_translation_rmse_m": (
                post_rpe["translation_rmse_m"]
                - pre_rpe["translation_rmse_m"]
            ),
            "rpe_rotation_rmse_rad": (
                post_rpe["rotation_rmse_rad"]
                - pre_rpe["rotation_rmse_rad"]
            ),
        },
        "map_geometry": map_geometry,
        "checks": checks,
        "ground_truth_used_for_constraints": False,
        "evaluation_method": (
            "Identical keyframe indices; independent SE(2) no-scale alignment, "
            "ATE over synchronized truth, consecutive-keyframe RPE, symmetric "
            "map nearest-neighbor geometry error."
        ),
        "artifacts": {
            "synchronized_ground_truth": str(
                OUTPUT / "KEYFRAME_SYNCHRONIZED_GT.csv"
            ),
            "pose_comparison": str(OUTPUT / "POSE_BEFORE_AFTER.csv"),
            "plot": str(OUTPUT / "PRE_POST_GROUND_TRUTH.png"),
        },
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
