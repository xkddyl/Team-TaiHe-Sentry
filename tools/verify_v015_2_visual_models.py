#!/usr/bin/env python3
"""Verify exported high/light RViz meshes against the extracted source bounds."""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/robot_model"
EXPORT = json.loads((OUTPUT / "RESULT.json").read_text(encoding="utf-8"))


def read_obj(path):
    vertices = []
    faces = 0
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if line.startswith("v "):
            vertices.append([float(value) for value in line.split()[1:4]])
        elif line.startswith("f "):
            faces += 1
    return np.asarray(vertices, dtype=np.float64), faces


def main():
    rows = {}
    checks = {
        "eleven_links": len(EXPORT["links"]) == 11,
        "high_and_light_urdf_present": all(
            (
                ROOT
                / f"models/Sentry_V015_2_RobotModel_{kind}.urdf"
            ).is_file()
            for kind in ("high", "light")
        ),
    }
    for link, source in EXPORT["links"].items():
        high_vertices, high_faces = read_obj(source["high_obj"])
        light_vertices, light_faces = read_obj(source["light_obj"])
        source_min = np.asarray(source["bounds_min_m"])
        source_max = np.asarray(source["bounds_max_m"])
        high_min = high_vertices.min(axis=0)
        high_max = high_vertices.max(axis=0)
        light_min = light_vertices.min(axis=0)
        light_max = light_vertices.max(axis=0)
        high_error = max(
            float(np.max(np.abs(high_min - source_min))),
            float(np.max(np.abs(high_max - source_max))),
        )
        light_error = max(
            float(np.max(np.abs(light_min - source_min))),
            float(np.max(np.abs(light_max - source_max))),
        )
        rows[link] = {
            "high_vertices": len(high_vertices),
            "high_faces": high_faces,
            "light_vertices": len(light_vertices),
            "light_faces": light_faces,
            "high_bounds_max_error_m": high_error,
            "light_bounds_max_error_m": light_error,
            "light_voxel_m": source["light_voxel_m"],
        }
    checks["high_bounds_within_1mm"] = all(
        row["high_bounds_max_error_m"] <= 0.001
        for row in rows.values()
    )
    checks["light_bounds_within_four_voxels"] = all(
        row["light_bounds_max_error_m"] <= 4.0 * row["light_voxel_m"]
        for row in rows.values()
    )
    for kind in ("high", "light"):
        tree = ET.parse(
            ROOT / f"models/Sentry_V015_2_RobotModel_{kind}.urdf"
        )
        links = tree.getroot().findall("link")
        joints = tree.getroot().findall("joint")
        checks[f"{kind}_urdf_eleven_links"] = len(links) == 11
        checks[f"{kind}_urdf_ten_joints"] = len(joints) == 10
        checks[f"{kind}_mesh_paths_exist"] = all(
            Path(
                link.find("visual/geometry/mesh")
                .attrib["filename"]
                .removeprefix("file://")
            ).is_file()
            for link in links
        )
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-ROBOT-MODEL-VERIFY-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_2_ROBOT_MODEL_RECONSTRUCTION_PASS"
            if all(checks.values())
            else "V015_2_ROBOT_MODEL_RECONSTRUCTION_FAIL"
        ),
        "default_model": EXPORT["default_urdf"],
        "high_model": EXPORT["high_urdf"],
        "links": rows,
        "checks": checks,
        "physics_assets_modified": False,
    }
    (OUTPUT / "MODEL_VERIFY.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
