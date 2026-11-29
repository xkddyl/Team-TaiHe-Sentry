#!/usr/bin/env python3
"""Compare Python defaults for SlamNode with the runtime YAML contract."""

from __future__ import annotations

import argparse
import ast
import json
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "ros2_ws/src/sentry_slam/sentry_slam/slam_node.py"
CONFIG = ROOT / "ros2_ws/src/sentry_slam/config/slam.yaml"
OUTPUT = ROOT / "manifests/SLAM_PARAMETER_AUDIT.json"

CRITICAL = (
    "lidar_frame",
    "voxel_size_m",
    "icp_max_correspondence_m",
    "icp_iterations",
    "icp_min_points",
    "icp_min_inlier_ratio",
    "icp_min_planar_condition_ratio",
    "icp_min_normal_observability_ratio",
    "map_voxel_size_m",
    "keyframe_translation_m",
    "keyframe_rotation_rad",
    "loop_keyframe_voxel_size_m",
    "enable_pose_graph",
    "pose_graph_optimize_online",
    "occupancy_resolution_m",
    "occupancy_min_height_m",
    "occupancy_max_height_m",
    "occupancy_ray_stride",
    "minimum_overwrite_keyframes",
    "allow_legacy_pickle_keyframes",
    "formal_map_directory",
    "allow_formal_map_overwrite",
    "profile_enabled",
    "profile_csv",
)


def source_defaults():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == "defaults"
            for target in node.targets
        ):
            result = {}
            for key, value in zip(node.value.keys, node.value.values):
                name = ast.literal_eval(key)
                try:
                    result[name] = ast.literal_eval(value)
                except (ValueError, TypeError):
                    if name in {
                        "formal_map_directory",
                        "map_directory",
                        "profile_csv",
                    }:
                        literals = [
                            child.value
                            for child in ast.walk(value)
                            if isinstance(child, ast.Constant)
                            and isinstance(child.value, str)
                            and (
                                child.value.startswith("maps/")
                                or child.value.startswith("runs/")
                            )
                        ]
                        if literals:
                            result[name] = str(ROOT / literals[0])
                    continue
            return result
    raise RuntimeError("SlamNode defaults dictionary not found")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    defaults = source_defaults()
    config = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))[
        "sentry_slam"
    ]["ros__parameters"]
    rows = []
    for name in sorted(set(CRITICAL) | set(defaults)):
        python_default = defaults.get(name, "MISSING")
        yaml_value = config.get(name, "MISSING")
        if name in {
            "formal_map_directory",
            "map_directory",
            "profile_csv",
        }:
            if python_default != "MISSING" and not Path(
                python_default
            ).is_absolute():
                python_default = str((ROOT / python_default).resolve())
            if yaml_value != "MISSING" and not Path(
                yaml_value
            ).is_absolute():
                yaml_value = str((ROOT / yaml_value).resolve())
        consistent = (
            python_default != "MISSING"
            and yaml_value != "MISSING"
            and python_default == yaml_value
        )
        rows.append(
            {
                "parameter": name,
                "python_default": python_default,
                "yaml_value": yaml_value,
                "configured_override": name in config,
                "consistent": consistent,
            }
        )
    result = {
        "schema": "TAIHE-SENTRY-SLAM-PARAMETER-AUDIT-001",
        "source": str(SOURCE),
        "config": str(CONFIG),
        "status": "PASS" if all(row["consistent"] for row in rows) else "FAIL",
        "rows": rows,
        "critical_parameters": list(CRITICAL),
        "declared_parameter_count": len(defaults),
        "config_only_parameters": sorted(
            set(config) - set(defaults)
        ),
        "code_defaults_missing_from_config": sorted(
            set(defaults) - set(config)
        ),
        "note": (
            "This is a source/config static contract audit. A ROS parameter "
            "dump from a live node is still required for runtime evidence."
        ),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["status"] == "PASS" else 1)


if __name__ == "__main__":
    main()
