#!/usr/bin/env python3
"""Analyze the bounded V015.4 live SLAM profile."""

from __future__ import annotations

import argparse
import csv
import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_INPUT = ROOT / "runs/slam_realtime/live_profile.csv"
CSV_OUTPUT = ROOT / "evaluation/slam_pipeline_profile.csv"
RESULT = ROOT / "runs/slam_realtime/RESULT.json"


def stats(values):
    array = np.asarray(values, dtype=float)
    array = array[np.isfinite(array)]
    if not len(array):
        return None
    return {
        "count": int(len(array)),
        "mean": float(np.mean(array)),
        "p50": float(np.percentile(array, 50)),
        "p95": float(np.percentile(array, 95)),
        "p99": float(np.percentile(array, 99)),
        "max": float(np.max(array)),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path, default=DEFAULT_INPUT)
    args = parser.parse_args()
    rows = list(csv.DictReader(args.input.open(encoding="utf-8")))
    if len(rows) < 20:
        raise RuntimeError("profile requires at least 20 processed frames")
    numeric = {
        key: np.asarray(
            [float(row[key]) for row in rows if row[key] not in {"", "None"}],
            dtype=float,
        )
        for key in (
            "wall_s",
            "stamp_s",
            "callback_gap_s",
            "preprocess_ms",
            "predict_ms",
            "icp_ms",
            "keyframe_ms",
            "backend_ms",
            "map_update_ms",
            "occupancy_ms",
            "publish_ms",
            "total_ms",
            "scan_points",
            "keyframes",
            "pose_graph_edges",
        )
    }
    stage = {
        key.removesuffix("_ms"): stats(numeric[key])
        for key in (
            "preprocess_ms",
            "predict_ms",
            "icp_ms",
            "keyframe_ms",
            "backend_ms",
            "map_update_ms",
            "occupancy_ms",
            "publish_ms",
            "total_ms",
        )
    }
    wall_span = float(numeric["wall_s"][-1] - numeric["wall_s"][0]) if "wall_s" in rows[0] else None
    stamp_span = float(numeric["stamp_s"][-1] - numeric["stamp_s"][0])
    # keyframe growth buckets allow comparison without dropping samples.
    keyframes = numeric["keyframes"].astype(int)
    buckets = []
    for low, high in ((0, 9), (10, 49), (50, 99), (100, 199), (200, 10**9)):
        mask = (keyframes >= low) & (keyframes <= high)
        if not mask.any():
            continue
        buckets.append(
            {
                "keyframe_range": [low, high if high < 10**9 else None],
                "samples": int(mask.sum()),
                "total_ms": stats(numeric["total_ms"][mask]),
                "occupancy_ms": stats(numeric["occupancy_ms"][mask]),
                "map_update_ms": stats(numeric["map_update_ms"][mask]),
            }
        )
    total = stats(numeric["total_ms"])
    gaps = stats(numeric["callback_gap_s"])
    checks = {
        "profile_has_samples": len(rows) >= 20,
        "p95_processing_below_100ms": total["p95"] < 100.0,
        "no_infinite_backend_block_observed": stage["backend"]["max"] < 100.0,
        "callback_gap_p95_below_one_second": gaps["p95"] < 1.0,
        "timestamps_monotonic": bool(np.all(np.diff(numeric["stamp_s"]) >= -1e-9)),
    }
    result = {
        "schema": "TAIHE-SENTRY-V0154-SLAM-REALTIME-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_4_SLAM_REALTIME_PROFILE_PASS_WITH_LIMITS"
            if all(checks.values())
            else "V015_4_SLAM_REALTIME_PROFILE_FAIL"
        ),
        "source": str(args.input),
        "samples": len(rows),
        "simulation_span_s": stamp_span,
        "wall_span_from_monotonic_s": wall_span,
        "derived_processing_hz_wall": (
            len(rows) / wall_span if wall_span and wall_span > 0 else None
        ),
        "stage_ms": stage,
        "callback_gap_s": gaps,
        "keyframe_growth": buckets,
        "checks": checks,
        "limitations": [
            "Bounded focused motion, not a full-field route.",
            "ROS callback timing does not include Isaac sensor scheduling before callback entry.",
            "Online pose-graph optimization is deferred to map save for this candidate.",
        ],
        "algorithm_change": {
            "pose_graph_optimize_online": False,
            "backend_policy": "defer accepted-loop optimization to map save",
            "online_algorithm_changes_to_pose_graph": "none",
        },
    }
    CSV_OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    with CSV_OUTPUT.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=tuple(rows[0].keys()),
            lineterminator="\n",
        )
        writer.writeheader()
        writer.writerows(rows)
    RESULT.parent.mkdir(parents=True, exist_ok=True)
    RESULT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
