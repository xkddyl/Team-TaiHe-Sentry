#!/usr/bin/env python3
"""Validate persisted historical SE(2) pose-graph optimization evidence."""

from __future__ import annotations

import json
import math
from datetime import datetime, timezone
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / "maps/rmul2027_3v3_v015_3"
OUTPUT = ROOT / "runs/pose_graph"
POSE_OUTPUT = ROOT / "maps/pose_graph"


def yaw_from_matrix(matrix):
    return math.atan2(float(matrix[1][0]), float(matrix[0][0]))


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    POSE_OUTPUT.mkdir(parents=True, exist_ok=True)
    graph = json.loads(
        (MAP / "pose_graph.json").read_text(encoding="utf-8")
    )
    optimizations = graph.get("optimizations", [])
    if not optimizations:
        raise RuntimeError("pose graph has no optimization history")
    final = optimizations[-1]
    updates = final.get("updates", [])
    translation_changes = np.asarray(
        [row["translation_change_m"] for row in updates], dtype=float
    )
    rotation_changes = np.asarray(
        [row["rotation_change_rad"] for row in updates], dtype=float
    )
    before = np.asarray(
        [row["before_pose"] for row in updates], dtype=float
    )
    after = np.asarray(
        [row["after_pose"] for row in updates], dtype=float
    )
    plt.figure(figsize=(9, 7))
    plt.plot(
        before[:, 0, 3],
        before[:, 1, 3],
        label="Before final optimization",
        linewidth=2,
    )
    plt.plot(
        after[:, 0, 3],
        after[:, 1, 3],
        label="After final optimization",
        linewidth=1.5,
    )
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.title("Historical keyframe correction")
    plt.savefig(OUTPUT / "POSE_GRAPH_BEFORE_AFTER.png", dpi=160)
    plt.close()
    optimized = {
        "schema": "S-ROS-FUSION-01-V015-3-OPTIMIZED-KEYFRAMES-001",
        "saved_utc": datetime.now(timezone.utc).isoformat(),
        "pose_count": len(after),
        "poses": after.tolist(),
        "yaw_rad": [yaw_from_matrix(row) for row in after],
        "source_pose_graph": str(MAP / "pose_graph.json"),
        "ground_truth_used": False,
    }
    (POSE_OUTPUT / "optimized_keyframes.json").write_text(
        json.dumps(optimized, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    loop_edges = [
        edge for edge in graph.get("edges", [])
        if edge.get("kind") == "loop" or edge.get("loop") is True
    ]
    checks = {
        "historical_keyframes_present": final.get("keyframe_count", 0) > 1,
        "odometry_edges_present": final.get("odometry_edge_count", 0) > 0,
        "real_loop_edges_present": final.get("loop_edge_count", 0) > 0,
        "historical_keyframes_changed": len(updates) > 1
        and float(np.max(translation_changes)) > 0.0,
        "cost_decreased": final.get("cost_after", math.inf)
        < final.get("cost_before", -math.inf),
        "optimization_succeeded": bool(final.get("success")),
        "ground_truth_excluded": final.get("ground_truth_used") is False,
        "optimized_pose_persisted": (
            POSE_OUTPUT / "optimized_keyframes.json"
        ).is_file(),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-POSE-GRAPH-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_2_POSE_GRAPH_OPTIMIZATION_PASS"
            if all(checks.values())
            else "V015_2_POSE_GRAPH_OPTIMIZATION_FAIL"
        ),
        "optimizer": "SciPy least_squares, SE(2), robust soft_l1",
        "keyframe_count": final.get("keyframe_count"),
        "edge_count": len(graph.get("edges", [])),
        "loop_edge_count": final.get("loop_edge_count"),
        "optimization_count": len(optimizations),
        "cost_before": final.get("cost_before"),
        "cost_after": final.get("cost_after"),
        "iterations": final.get("iterations"),
        "optimization_time_ms": final.get("optimization_time_ms"),
        "updates_in_final_optimization": len(updates),
        "translation_change_m": {
            "mean": float(np.mean(translation_changes)),
            "p95": float(np.percentile(translation_changes, 95)),
            "maximum": float(np.max(translation_changes)),
        },
        "rotation_change_rad": {
            "mean": float(np.mean(rotation_changes)),
            "p95": float(np.percentile(rotation_changes, 95)),
            "maximum": float(np.max(rotation_changes)),
        },
        "trajectory_ate_before_after": "BLOCKED",
        "trajectory_ate_reason": (
            "The persisted graph does not contain synchronized pre/post-"
            "optimization poses paired to independent Ground Truth at every "
            "keyframe. Reporting a pre/post ATE would require counterfactual "
            "map reconstruction not present in the original run."
        ),
        "checks": checks,
        "artifacts": {
            "pose_graph": str(MAP / "pose_graph.json"),
            "keyframes": str(MAP / "keyframes/keyframes.json"),
            "optimized_poses": str(
                POSE_OUTPUT / "optimized_keyframes.json"
            ),
            "plot": str(OUTPUT / "POSE_GRAPH_BEFORE_AFTER.png"),
        },
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
