#!/usr/bin/env python3
"""Analyze the saved probability occupancy map and pose-graph result."""

from __future__ import annotations

import csv
import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / "maps/rmul2027_3v3_v015_3"
OUTPUT = ROOT / "runs/occupancy_mapping"
CRITERIA = json.loads(
    (ROOT / "config/V015_2_ACCEPTANCE_CRITERIA.json").read_text(
        encoding="utf-8"
    )
)


def read_pgm(path):
    data = path.read_bytes()
    parts = data.split(maxsplit=4)
    if parts[0] != b"P5":
        raise RuntimeError("expected binary PGM")
    width = int(parts[1])
    height = int(parts[2])
    maximum = int(parts[3])
    pixels = np.frombuffer(parts[4], dtype=np.uint8)
    # map.pgm stores row zero at the bottom (usual ROS map convention), while
    # occupancy_probability.npy uses row zero at minimum Y. Normalize PGM back
    # to the numeric grid before indexing it with map coordinates.
    return np.flipud(pixels.reshape(height, width)), maximum


def parse_map_yaml(path):
    result = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if ":" not in line:
            continue
        key, value = line.split(":", 1)
        result[key.strip()] = value.strip()
    result["resolution"] = float(result["resolution"])
    return result


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    pgm, maximum = read_pgm(MAP / "map.pgm")
    yaml = parse_map_yaml(MAP / "map.yaml")
    metadata = json.loads(
        (MAP / "map_metadata.yaml").read_text(encoding="utf-8")
    )
    probability = np.flipud(np.load(MAP / "occupancy_probability.npy"))
    pose_graph = json.loads(
        (MAP / "pose_graph.json").read_text(encoding="utf-8")
    )
    unknown = pgm == 205
    free = pgm == 254
    occupied = pgm == 0
    region = CRITERIA["full_field_mapping"]["evaluable_region"]
    resolution = yaml["resolution"]
    origin = [
        float(value.strip())
        for value in yaml["origin"].strip("[]").split(",")
    ]
    result_path = ROOT / "runs/full_field_mapping/RESULT.json"
    if result_path.is_file():
        samples = json.loads(
            result_path.read_text(encoding="utf-8")
        )["trajectory_samples"]
    else:
        with (
            ROOT
            / "baseline_v015_2/receipts/"
            "FULL_FIELD_MAPPING_TRAJECTORY.csv"
        ).open(encoding="utf-8") as stream:
            samples = [
                {
                    "sim_s": float(row["sim_s"]),
                    "truth_position": [
                        float(row["truth_x"]),
                        float(row["truth_y"]),
                        float(row["truth_z"]),
                    ],
                    "slam_position": [
                        float(row["slam_x"]),
                        float(row["slam_y"]),
                        float(row["slam_z"]),
                    ],
                }
                for row in csv.DictReader(stream)
            ]
    estimated = np.asarray(
        [row["slam_position"] for row in samples], dtype=float
    )
    truth = np.asarray(
        [row["truth_position"] for row in samples], dtype=float
    )
    estimated_center = estimated.mean(axis=0)
    truth_center = truth.mean(axis=0)
    left = estimated[:, :2] - estimated_center[:2]
    right = truth[:, :2] - truth_center[:2]
    yaw = np.arctan2(
        np.sum(left[:, 0] * right[:, 1] - left[:, 1] * right[:, 0]),
        np.sum(left[:, 0] * right[:, 0] + left[:, 1] * right[:, 1]),
    )
    map_to_world_rotation = np.eye(3)
    map_to_world_rotation[:2, :2] = [
        [np.cos(yaw), -np.sin(yaw)],
        [np.sin(yaw), np.cos(yaw)],
    ]
    map_to_world_translation = np.zeros(3)
    map_to_world_translation[:2] = (
        truth_center[:2]
        - map_to_world_rotation[:2, :2] @ estimated_center[:2]
    )
    xs = origin[0] + (np.arange(pgm.shape[1]) + 0.5) * resolution
    ys = origin[1] + (np.arange(pgm.shape[0]) + 0.5) * resolution
    map_x, map_y = np.meshgrid(xs, ys)
    map_xyz = np.stack(
        [map_x, map_y, np.zeros_like(map_x)], axis=-1
    ).reshape(-1, 3)
    world = (
        map_xyz @ map_to_world_rotation.T + map_to_world_translation
    )
    region_mask = (
        (world[:, 0] >= region["min_x_m"])
        & (world[:, 0] <= region["max_x_m"])
        & (world[:, 1] >= region["min_y_m"])
        & (world[:, 1] <= region["max_y_m"])
    ).reshape(pgm.shape)
    region_known = (~unknown)[region_mask]
    coverage = float(region_known.mean()) if region_known.size else 0.0
    rows = []
    for y in range(pgm.shape[0]):
        for x in range(pgm.shape[1]):
            state = (
                "OCCUPIED"
                if occupied[y, x]
                else "FREE"
                if free[y, x]
                else "UNKNOWN"
            )
            rows.append(
                {
                    "x_m": float(xs[x]),
                    "y_m": float(ys[y]),
                    "state": state,
                    "probability": float(probability[y, x]),
                }
            )
    with (OUTPUT / "occupancy_cells.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    checks = {
        "free_cells_present": int(free.sum()) > 0,
        "occupied_cells_present": int(occupied.sum()) > 0,
        "unknown_cells_present": int(unknown.sum()) > 0,
        "regional_coverage_at_least_90pct": (
            coverage
            >= CRITERIA["full_field_mapping"]["known_cell_coverage_min"]
        ),
        "pose_graph_edges_present": len(
            pose_graph.get("edges", [])
        )
        > 0,
        "pose_graph_optimization_present": len(
            pose_graph.get("optimizations", [])
        )
        > 0,
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-OCCUPANCY-MAPPING-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_3_OCCUPANCY_RAY_INTEGRATION_PASS"
            if all(checks.values())
            else "V015_3_OCCUPANCY_RAY_INTEGRATION_FAIL"
        ),
        "map_directory": str(MAP),
        "resolution_m": resolution,
        "origin_m": origin,
        "height_range_m": metadata["occupancy_height_range_m"],
        "occupied_threshold_log_odds": metadata[
            "occupancy_occupied_threshold_log_odds"
        ],
        "free_threshold_log_odds": metadata[
            "occupancy_free_threshold_log_odds"
        ],
        "cells": {
            "free": int(free.sum()),
            "occupied": int(occupied.sum()),
            "unknown": int(unknown.sum()),
            "maximum_value": maximum,
        },
        "regional_coverage_fraction": coverage,
        "pose_graph": {
            "edge_count": len(pose_graph.get("edges", [])),
            "optimization_count": len(
                pose_graph.get("optimizations", [])
            ),
        },
        "checks": checks,
        "algorithm": (
            "actual LiDAR range endpoints rasterized with Bresenham rays "
            "and log-odds updates at historical keyframe poses"
        ),
        "ground_truth_used_for_occupancy": False,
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
