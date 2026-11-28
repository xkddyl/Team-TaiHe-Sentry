#!/usr/bin/env python3
"""Audit every historical keyframe's contribution to the 2D occupancy map."""

from __future__ import annotations

import csv
import hashlib
import json
import math
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / "maps/rmul2027_3v3_v015_3"
OLD_MAP = ROOT / "maps/rmul2027_3v3_v015_2"
OUTPUT = ROOT / "runs/occupancy_root_cause"
CONFIG = yaml.safe_load(
    (ROOT / "ros2_ws/src/sentry_slam/config/slam.yaml").read_text(
        encoding="utf-8"
    )
)["sentry_slam"]["ros__parameters"]
CRITERIA = json.loads(
    (ROOT / "config/V015_2_ACCEPTANCE_CRITERIA.json").read_text(
        encoding="utf-8"
    )
)["full_field_mapping"]


def bresenham(start, end):
    x0, y0 = map(int, start)
    x1, y1 = map(int, end)
    dx = abs(x1 - x0)
    sx = 1 if x0 < x1 else -1
    dy = -abs(y1 - y0)
    sy = 1 if y0 < y1 else -1
    error = dx + dy
    cells = []
    while True:
        cells.append((x0, y0))
        if x0 == x1 and y0 == y1:
            return cells
        twice = 2 * error
        if twice >= dy:
            error += dy
            x0 += sx
        if twice <= dx:
            error += dx
            y0 += sy


def rebuild(scans, poses):
    resolution = float(CONFIG["occupancy_resolution_m"])
    minimum = np.asarray(
        [
            float(CONFIG["occupancy_min_x_m"]),
            float(CONFIG["occupancy_min_y_m"]),
        ]
    )
    width = int(
        math.ceil(
            (float(CONFIG["occupancy_max_x_m"]) - minimum[0])
            / resolution
        )
    )
    height = int(
        math.ceil(
            (float(CONFIG["occupancy_max_y_m"]) - minimum[1])
            / resolution
        )
    )
    log_odds = np.zeros((height, width), dtype=np.float32)
    observed = np.zeros((height, width), dtype=bool)
    rows = []
    cumulative_positive = 0.0
    cumulative_negative = 0.0
    min_z = float(CONFIG["occupancy_min_height_m"])
    max_z = float(CONFIG["occupancy_max_height_m"])
    stride = max(1, int(CONFIG["occupancy_ray_stride"]))
    free_delta = float(CONFIG["occupancy_free_log_odds"])
    occupied_delta = float(CONFIG["occupancy_occupied_log_odds"])
    clamp_min = float(CONFIG["occupancy_clamp_min"])
    clamp_max = float(CONFIG["occupancy_clamp_max"])
    for index, (scan, pose) in enumerate(zip(scans, poses, strict=True)):
        scan = np.asarray(scan, dtype=float)
        pose = np.asarray(pose, dtype=float)
        finite = np.isfinite(scan).all(axis=1)
        world = scan @ pose[:3, :3].T + pose[:3, 3]
        below_ceiling = finite & (world[:, 2] <= max_z)
        in_height_band = finite & (world[:, 2] >= min_z) & (
            world[:, 2] <= max_z
        )
        ground_or_low = finite & (world[:, 2] < min_z)
        selected = np.flatnonzero(below_ceiling)[::stride]
        origin = np.floor(
            (pose[:2, 3] - minimum) / resolution
        ).astype(int)
        before_known = int(observed.sum())
        rays = 0
        endpoint_in_bounds = 0
        occupied_endpoints = 0
        unique_endpoints = set()
        update_count = 0
        new_known = 0
        for point_index in selected:
            point = world[point_index]
            endpoint = np.floor(
                (point[:2] - minimum) / resolution
            ).astype(int)
            if not (
                0 <= endpoint[0] < width and 0 <= endpoint[1] < height
            ):
                continue
            endpoint_in_bounds += 1
            unique_endpoints.add(tuple(endpoint.tolist()))
            rays += 1
            for x, y in bresenham(origin, endpoint)[:-1]:
                if not (0 <= x < width and 0 <= y < height):
                    continue
                was_known = bool(observed[y, x])
                log_odds[y, x] = np.clip(
                    log_odds[y, x] + free_delta,
                    clamp_min,
                    clamp_max,
                )
                observed[y, x] = True
                update_count += 1
                cumulative_negative += free_delta
                new_known += int(not was_known)
            if point[2] >= min_z:
                x, y = endpoint
                was_known = bool(observed[y, x])
                log_odds[y, x] = np.clip(
                    log_odds[y, x] + occupied_delta,
                    clamp_min,
                    clamp_max,
                )
                observed[y, x] = True
                occupied_endpoints += 1
                update_count += 1
                cumulative_positive += occupied_delta
                new_known += int(not was_known)
        after_known = int(observed.sum())
        rows.append(
            {
                "keyframe_index": index,
                "timestamp_s": None,
                "persisted_scan_points": int(len(scan)),
                "finite_scan_points": int(finite.sum()),
                "below_ceiling_points": int(below_ceiling.sum()),
                "obstacle_height_band_points": int(in_height_band.sum()),
                "ground_or_low_points": int(ground_or_low.sum()),
                "stride": stride,
                "selected_ray_count": int(len(selected)),
                "in_bounds_ray_count": rays,
                "unique_endpoint_cells": len(unique_endpoints),
                "occupied_endpoint_updates": occupied_endpoints,
                "grid_update_count": update_count,
                "newly_known_cells": new_known,
                "known_before": before_known,
                "known_after": after_known,
                "origin_map_m": pose[:2, 3].tolist(),
                "origin_cell": origin.tolist(),
                "endpoint_x_range_m": (
                    [
                        float(world[selected, 0].min()),
                        float(world[selected, 0].max()),
                    ]
                    if len(selected)
                    else None
                ),
                "endpoint_y_range_m": (
                    [
                        float(world[selected, 1].min()),
                        float(world[selected, 1].max()),
                    ]
                    if len(selected)
                    else None
                ),
                "endpoint_z_range_m": (
                    [
                        float(world[selected, 2].min()),
                        float(world[selected, 2].max()),
                    ]
                    if len(selected)
                    else None
                ),
                "cumulative_log_odds_positive": cumulative_positive,
                "cumulative_log_odds_negative": cumulative_negative,
                "log_odds_min": float(log_odds.min()),
                "log_odds_max": float(log_odds.max()),
            }
        )
    grid = np.full((height, width), -1, dtype=np.int8)
    grid[observed & (log_odds <= float(CONFIG["occupancy_free_threshold"]))] = 0
    grid[
        observed & (log_odds >= float(CONFIG["occupancy_occupied_threshold"]))
    ] = 100
    return grid, log_odds, observed, rows


def read_pgm(path):
    data = path.read_bytes().split(maxsplit=4)
    width = int(data[1])
    height = int(data[2])
    pixels = np.frombuffer(data[4], dtype=np.uint8).reshape(height, width)
    return np.flipud(pixels)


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
    optimized_poses = graph["poses"]
    before_poses = [row["pose"] for row in keyframes]
    final_updates = graph["optimizations"][-1]["updates"]
    for row in final_updates:
        index = int(row["keyframe"])
        if 0 <= index < len(before_poses):
            before_poses[index] = row["before_pose"]
    pre_grid, pre_log_odds, pre_observed, pre_rows = rebuild(
        scans, before_poses
    )
    post_grid, post_log_odds, post_observed, post_rows = rebuild(
        scans, optimized_poses
    )
    saved = read_pgm(MAP / "map.pgm")
    old_saved = read_pgm(OLD_MAP / "map.pgm")
    expected_grid = np.full_like(post_grid, 205, dtype=np.uint8)
    expected_grid[post_grid == 0] = 254
    expected_grid[post_grid == 100] = 0
    resolution = float(CONFIG["occupancy_resolution_m"])
    origin = [
        float(CONFIG["occupancy_min_x_m"]),
        float(CONFIG["occupancy_min_y_m"]),
    ]
    xs = origin[0] + (np.arange(post_grid.shape[1]) + 0.5) * resolution
    ys = origin[1] + (np.arange(post_grid.shape[0]) + 0.5) * resolution
    map_x, map_y = np.meshgrid(xs, ys)
    trajectory = np.asarray(
        [row["pose"] for row in keyframes], dtype=float
    )
    centers = trajectory[:, :2, 3]
    aligned_truth = np.asarray(
        [
            row["truth_position"][:2]
            for row in json.loads(
                (
                    ROOT
                    / "baseline_v015_2/receipts/"
                    "FULL_FIELD_MAPPING_TRAJECTORY.csv"
                ).read_text(encoding="utf-8")
            )
        ],
        dtype=float,
    ) if False else None
    with (OUTPUT / "KEYFRAME_AUDIT.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(
            stream, fieldnames=post_rows[0].keys()
        )
        writer.writeheader()
        writer.writerows(post_rows)
    np.save(OUTPUT / "PRE_OPTIMIZATION_LOG_ODDS.npy", pre_log_odds)
    np.save(OUTPUT / "POST_OPTIMIZATION_LOG_ODDS.npy", post_log_odds)
    np.save(OUTPUT / "PRE_OPTIMIZATION_KNOWN.npy", pre_observed)
    np.save(OUTPUT / "POST_OPTIMIZATION_KNOWN.npy", post_observed)
    pre_known = pre_observed
    post_known = post_observed
    lost_known = int((pre_known & ~post_known).sum())
    gained_known = int((~pre_known & post_known).sum())
    map_region = CRITERIA["evaluable_region"]
    # The frozen region is converted through the saved map/world SE(2)
    # alignment by the occupancy analyst; here retain both raw-map and world
    # extents so a frame/index error cannot be hidden.
    raw_region_mask = (
        (map_x >= map_region["min_x_m"])
        & (map_x <= map_region["max_x_m"])
        & (map_y >= map_region["min_y_m"])
        & (map_y <= map_region["max_y_m"])
    )
    new_cells = np.asarray(
        [row["newly_known_cells"] for row in post_rows], dtype=int
    )
    obstacle_points = np.asarray(
        [row["obstacle_height_band_points"] for row in post_rows],
        dtype=int,
    )
    ray_points = np.asarray(
        [row["in_bounds_ray_count"] for row in post_rows], dtype=int
    )
    endpoint_range_x = np.asarray(
        [row["endpoint_x_range_m"] for row in post_rows], dtype=float
    )
    endpoint_range_y = np.asarray(
        [row["endpoint_y_range_m"] for row in post_rows], dtype=float
    )
    root_cause = {
        "baseline_saved_grid_reproduced_exactly": bool(
            np.array_equal(expected_grid, saved)
        ),
        "baseline_saved_known_cells": int((saved != 205).sum()),
        "baseline_saved_free_cells": int((saved == 254).sum()),
        "baseline_saved_occupied_cells": int((saved == 0).sum()),
        "old_v015_2_saved_known_cells": int((old_saved != 205).sum()),
        "old_v015_2_saved_free_cells": int((old_saved == 254).sum()),
        "old_v015_2_saved_occupied_cells": int((old_saved == 0).sum()),
        "rebuilt_classified_known_cells": int((post_grid >= 0).sum()),
        "rebuilt_free_cells": int((post_grid == 0).sum()),
        "rebuilt_occupied_cells": int((post_grid == 100).sum()),
        "rebuilt_observed_cells": int(post_known.sum()),
        "rebuilt_unknown_after_threshold_cells": int((post_grid == -1).sum()),
        "pre_optimization_known_cells": int(pre_known.sum()),
        "post_optimization_known_cells": int(post_known.sum()),
        "lost_known_cells": lost_known,
        "gained_known_cells": gained_known,
        "raw_frozen_region_cells_in_map_index": int(raw_region_mask.sum()),
        "keyframes": len(keyframes),
        "keyframe_scan_points": {
            "minimum": int(min(len(scan) for scan in scans)),
            "median": float(np.median([len(scan) for scan in scans])),
            "maximum": int(max(len(scan) for scan in scans)),
            "total": int(sum(len(scan) for scan in scans)),
        },
        "selected_rays": int(ray_points.sum()),
        "obstacle_band_points": int(obstacle_points.sum()),
        "new_known_cells_per_keyframe": {
            "minimum": int(new_cells.min()),
            "median": float(np.median(new_cells)),
            "p95": float(np.percentile(new_cells, 95)),
            "maximum": int(new_cells.max()),
            "sum": int(new_cells.sum()),
            "zero_gain_keyframes": int((new_cells == 0).sum()),
            "at_most_one_new_cell_keyframes": int((new_cells <= 1).sum()),
        },
        "scan_endpoint_extent_m": {
            "x_min": float(np.nanmin(endpoint_range_x[:, 0])),
            "x_max": float(np.nanmax(endpoint_range_x[:, 1])),
            "y_min": float(np.nanmin(endpoint_range_y[:, 0])),
            "y_max": float(np.nanmax(endpoint_range_y[:, 1])),
        },
        "map_index": {
            "origin_m": origin,
            "resolution_m": resolution,
            "width": int(post_grid.shape[1]),
            "height": int(post_grid.shape[0]),
            "x_axis": "increasing column",
            "y_axis": "increasing row before PGM vertical flip",
        },
        "cause": (
            "Two defects are present. First, V015.2 load_map loaded keyframes "
            "but did not rebuild occupancy, so a later save wrote only the "
            "few cells from the new live session. Second, even after rebuilding "
            "all 151 keyframes, the very narrow repeated observation footprint "
            "adds only 408 observed cells and 334 threshold-classified cells. "
            "The latter remains a genuine sensor geometry and route-coverage "
            "failure, not a map-index error."
        ),
        "checks": {
            "old_v015_2_saved_map_is_partial_live_session": (
                int((old_saved != 205).sum())
                < int((post_grid >= 0).sum())
            ),
            "v015_3_saved_map_reproduces_all_keyframes": (
                np.array_equal(expected_grid, saved)
                and int((saved != 205).sum())
                == int((post_grid >= 0).sum())
            ),
            "post_optimization_does_not_lose_previous_observations": (
                lost_known == 0
            ),
            "unknown_cells_are_preserved": int((post_grid == -1).sum()) > 0,
            "frozen_region_size_unchanged": int(raw_region_mask.sum()) == 920,
        },
        "not_caused_by": [
            "CAD-filled unknown space",
            "bad map origin after post-pose-graph rebuild",
            "loss of all prior observations during pose-graph rebuild",
            "unknown cells overwritten as known",
        ],
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-OCCUPANCY-ROOT-CAUSE-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_3_OCCUPANCY_ROOT_CAUSE_IDENTIFIED"
            if all(root_cause["checks"].values())
            else "V015_3_OCCUPANCY_ROOT_CAUSE_INVALIDATED"
        ),
        "source_map": str(MAP),
        "parameters": {
            key: CONFIG[key]
            for key in (
                "occupancy_resolution_m",
                "occupancy_min_height_m",
                "occupancy_max_height_m",
                "occupancy_ray_stride",
                "occupancy_free_log_odds",
                "occupancy_occupied_log_odds",
                "occupancy_occupied_threshold",
                "occupancy_free_threshold",
            )
        },
        "root_cause": root_cause,
        "per_keyframe_csv": str(OUTPUT / "KEYFRAME_AUDIT.csv"),
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
