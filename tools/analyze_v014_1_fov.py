#!/usr/bin/env python3
"""Analyze the fixed-installation Camera/LiDAR solid-angle overlap."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs/v014_1_fusion/FOV_OVERLAP.json"


def main() -> int:
    camera = yaml.safe_load(
        (ROOT / "config/camera_intrinsics_sim.yaml").read_text()
    )
    extrinsics = yaml.safe_load(
        (ROOT / "config/lidar_camera_extrinsics_sim.yaml").read_text()
    )
    matrix = np.asarray(
        extrinsics["matrix_column_vector_t_camera_from_lidar"], dtype=float
    )
    fx = float(camera["fx"])
    fy = float(camera["fy"])
    cx = float(camera["cx"])
    cy = float(camera["cy"])
    width = int(camera["width"])
    height = int(camera["height"])
    azimuth_deg = np.arange(0.0, 360.0, 1.0)
    elevation_deg = np.arange(-7.0, 52.0 + 1.0e-9, 0.5)
    azimuth_grid, elevation_grid = np.meshgrid(
        azimuth_deg, elevation_deg, indexing="ij"
    )
    az = np.deg2rad(azimuth_grid.ravel())
    el = np.deg2rad(elevation_grid.ravel())
    rays_lidar = np.column_stack(
        (
            np.cos(el) * np.cos(az),
            np.cos(el) * np.sin(az),
            np.sin(el),
        )
    )
    rays_camera = rays_lidar @ matrix[:3, :3].T
    front = rays_camera[:, 2] > 1.0e-9
    u = np.full(len(rays_camera), np.nan)
    v = np.full(len(rays_camera), np.nan)
    u[front] = fx * rays_camera[front, 0] / rays_camera[front, 2] + cx
    v[front] = fy * rays_camera[front, 1] / rays_camera[front, 2] + cy
    inside = (
        front
        & (u >= 0.0)
        & (u < width)
        & (v >= 0.0)
        & (v < height)
    )
    camera_hfov = math.degrees(2.0 * math.atan(width / (2.0 * fx)))
    camera_vfov = math.degrees(2.0 * math.atan(height / (2.0 * fy)))
    azimuths = azimuth_grid.ravel()[inside]
    elevations = elevation_grid.ravel()[inside]
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-FOV-OVERLAP-001",
        "source": "SIMULATION_GROUND_TRUTH",
        "camera": {
            "horizontal_fov_deg": camera_hfov,
            "vertical_fov_deg": camera_vfov,
            "width": width,
            "height": height,
            "fx": fx,
            "fy": fy,
        },
        "lidar": {
            "horizontal_fov_deg": 360.0,
            "vertical_min_deg": -7.0,
            "vertical_max_deg": 52.0,
            "model": "RTX rotary surrogate",
        },
        "overlap": {
            "ray_samples": int(len(rays_lidar)),
            "rays_inside_camera_image": int(inside.sum()),
            "sampled_solid_angle_fraction": (
                float(inside.mean()) if inside.size else 0.0
            ),
            "horizontal_span_deg": (
                [
                    float(azimuths.min()),
                    float(azimuths.max()),
                ]
                if azimuths.size
                else None
            ),
            "vertical_span_deg": (
                [
                    float(elevations.min()),
                    float(elevations.max()),
                ]
                if elevations.size
                else None
            ),
        },
        "limitations": [
            "This is geometric solid-angle overlap of the authored simulation model, not measured physical sensor FOV.",
            "The LiDAR is a rotary surrogate; its density is not the Livox non-repetitive trajectory.",
            "Natural field visibility and surface incidence further reduce actual projected point counts.",
        ],
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
