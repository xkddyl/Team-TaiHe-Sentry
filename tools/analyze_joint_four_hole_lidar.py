#!/usr/bin/env python3
"""Extract robust board-plane and lower-hole features from a LiDAR snapshot."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]


def fit_plane(points):
    selected = np.asarray(points, dtype=float)
    for _ in range(6):
        centroid = selected.mean(axis=0)
        _, _, vh = np.linalg.svd(selected - centroid, full_matrices=False)
        normal = vh[-1]
        residual = (selected - centroid) @ normal
        median = float(np.median(residual))
        mad = float(np.median(np.abs(residual - median))) + 1.0e-6
        keep = np.abs(residual - median) < max(0.006, 3.0 * 1.4826 * mad)
        if keep.sum() < max(12, int(0.65 * len(selected))):
            break
        if keep.sum() == len(selected):
            break
        selected = selected[keep]
    centroid = selected.mean(axis=0)
    _, _, vh = np.linalg.svd(selected - centroid, full_matrices=False)
    normal = vh[-1]
    if float(np.dot(normal, -centroid)) < 0.0:
        normal = -normal
    residual = (selected - centroid) @ normal
    return {
        "points": selected,
        "centroid_lidar_m": centroid,
        "normal_lidar": normal,
        "rms_m": float(np.sqrt(np.mean(residual**2))),
        "p95_abs_m": float(np.percentile(np.abs(residual), 95)),
    }


def hole_score(a, b, a_centers, b_center, radius):
    distances = [
        np.linalg.norm(
            np.column_stack((a - center, b - b_center)), axis=1
        )
        for center in a_centers
    ]
    nearest = np.min(np.stack(distances), axis=0)
    inner = nearest < radius * 0.78
    annulus = (nearest >= radius * 1.03) & (nearest < radius * 1.55)
    inner_density = inner.sum() / (np.pi * (radius * 0.78) ** 2)
    annulus_density = annulus.sum() / (
        np.pi * radius**2 * (1.55**2 - 1.03**2)
    )
    return float(annulus_density - 3.0 * inner_density), int(inner.sum()), int(
        annulus.sum()
    )


def extract(sample_dir, observability, radius=0.105, half_spacing=0.309):
    points = np.load(sample_dir / "lidar_xyz.npy").astype(float)
    sensor = np.asarray(observability["lidar"]["world_matrix"], dtype=float)
    board = np.asarray(observability["board_world_matrix"], dtype=float)
    points_h = np.column_stack((points, np.ones(len(points))))
    world = (points_h @ sensor)[:, :3]
    local_nominal = (np.column_stack((world, np.ones(len(world)))) @ np.linalg.inv(board))[:, :3]
    candidate = (
        (np.abs(local_nominal[:, 0] - 0.015) < 0.045)
        & (np.abs(local_nominal[:, 1]) < 0.66)
        & (local_nominal[:, 2] > -0.66)
        & (local_nominal[:, 2] < 0.30)
    )
    plane = fit_plane(points[candidate])
    plane_points = plane["points"]
    normal = plane["normal_lidar"]
    # OpenUSD matrices are stored/read here in row-vector convention:
    # world = local_row @ matrix, so local basis vectors are matrix rows.
    board_up_world = board[2, :3]
    world_to_lidar = np.linalg.inv(sensor[:3, :3])
    up_hint = board_up_world @ world_to_lidar
    up = up_hint - np.dot(up_hint, normal) * normal
    up /= np.linalg.norm(up)
    if np.dot(up, up_hint) < 0:
        up = -up
    width = np.cross(up, normal)
    width /= np.linalg.norm(width)
    relative = plane_points - plane["centroid_lidar_m"]
    a = relative @ width
    b = relative @ up
    a_low, a_high = np.percentile(a, [1.0, 99.0])
    a_center = float(0.5 * (a_low + a_high))
    a_centers = [a_center - half_spacing, a_center + half_spacing]
    b_low, b_high = np.percentile(b, [1.0, 99.0])
    search = np.arange(b_low - 0.04, b_high + 0.12, 0.005)
    scored = [
        (
            *hole_score(a, b, a_centers, float(center), radius),
            float(center),
        )
        for center in search
    ]
    score, inner_count, annulus_count, b_hole = max(
        scored, key=lambda row: row[0]
    )
    b_center = b_hole + 0.306
    origin_print = (
        plane["centroid_lidar_m"]
        + a_center * width
        + b_center * up
    )
    origin = origin_print - 0.015 * normal
    rotation_lidar_from_board = np.column_stack(
        (normal, width, up)
    )
    translation_lidar_from_board = origin
    holes_lidar = np.asarray(
        [
            origin_print
            + (a_center + sign * half_spacing - a_center) * width
            + (b_hole - b_center) * up
            for sign in (-1, 1)
        ]
    )
    return {
        "sample": sample_dir.name,
        "candidate_count": int(candidate.sum()),
        "plane_point_count": int(len(plane_points)),
        "plane": {
            "centroid_lidar_m": plane["centroid_lidar_m"].tolist(),
            "normal_lidar": normal.tolist(),
            "rms_m": plane["rms_m"],
            "p95_abs_m": plane["p95_abs_m"],
        },
        "plane_points_lidar_m": plane_points.tolist(),
        "board_axes_lidar": {
            "front_normal": normal.tolist(),
            "width": width.tolist(),
            "up": up.tolist(),
        },
        "board_a_range_m": [float(a_low), float(a_high)],
        "board_b_range_m": [float(b_low), float(b_high)],
        "hole_search": {
            "score": score,
            "inner_point_count": inner_count,
            "annulus_point_count": annulus_count,
            "hole_center_b_m": b_hole,
            "board_center_b_m": b_center,
        },
        "rotation_lidar_from_board": rotation_lidar_from_board.tolist(),
        "translation_lidar_from_board_m": translation_lidar_from_board.tolist(),
        "lower_hole_centers_lidar_m": holes_lidar.tolist(),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--sample",
        type=Path,
        default=ROOT
        / "calibration/datasets/extrinsics/observability_four_hole",
    )
    parser.add_argument(
        "--observability",
        type=Path,
        default=ROOT / "runs/opencalib_scene/RUNTIME_OBSERVABILITY.json",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "runs/opencalib_extrinsics/FEATURE_TEST.json",
    )
    args = parser.parse_args()
    result = extract(
        args.sample,
        json.loads(args.observability.read_text(encoding="utf-8")),
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
