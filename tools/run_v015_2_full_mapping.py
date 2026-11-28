#!/usr/bin/env python3
"""Run a bounded 30-60 m real PhysX mapping route in the 3V3 field."""

from __future__ import annotations

import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Trigger

from run_v015_mapping_route import (
    RouteNode,
    interpolate_history_at_samples,
    json_safe,
    pose,
    stamp,
    wheel_contact_observed,
    yaw,
)


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/full_field_mapping"
MAP_DIRECTORY = ROOT / "maps/rmul2027_3v3_v015_3"
CRITERIA = json.loads(
    (ROOT / "config/V015_2_ACCEPTANCE_CRITERIA.json").read_text(
        encoding="utf-8"
    )
)


class FullMappingNode(RouteNode):
    def __init__(self):
        super().__init__()
        self.occupancy = None
        self.create_subscription(
            OccupancyGrid,
            "/map",
            lambda message: setattr(self, "occupancy", message),
            2,
        )
        self.save_client = self.create_client(
            Trigger, "/sentry/slam/save_map"
        )

    def call_trigger(self, client):
        if not client.wait_for_service(timeout_sec=20.0):
            raise RuntimeError(f"unavailable service: {client.srv_name}")
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"service timeout: {client.srv_name}")
        return future.result()


def rigid_align(estimated, truth):
    """Fit the planar SLAM pose graph with an SE(2), no-scale transform."""
    estimated_xy = estimated[:, :2]
    truth_xy = truth[:, :2]
    estimated_center = estimated_xy.mean(axis=0)
    truth_center = truth_xy.mean(axis=0)
    left = estimated_xy - estimated_center
    right = truth_xy - truth_center
    yaw = math.atan2(
        float(np.sum(left[:, 0] * right[:, 1] - left[:, 1] * right[:, 0])),
        float(np.sum(left[:, 0] * right[:, 0] + left[:, 1] * right[:, 1])),
    )
    rotation = np.eye(3)
    rotation[:2, :2] = [
        [math.cos(yaw), -math.sin(yaw)],
        [math.sin(yaw), math.cos(yaw)],
    ]
    translation = np.zeros(3)
    translation[:2] = truth_center - rotation[:2, :2] @ estimated_center
    return rotation, translation


def occupancy_summary(message, region, map_to_world_rotation, map_to_world_translation):
    resolution = float(message.info.resolution)
    origin_x = float(message.info.origin.position.x)
    origin_y = float(message.info.origin.position.y)
    width = int(message.info.width)
    height = int(message.info.height)
    grid = np.asarray(message.data, dtype=np.int8).reshape(height, width)
    map_x, map_y = np.meshgrid(
        origin_x + (np.arange(width) + 0.5) * resolution,
        origin_y + (np.arange(height) + 0.5) * resolution,
    )
    map_xyz = np.stack(
        [map_x, map_y, np.zeros_like(map_x)], axis=-1
    ).reshape(-1, 3)
    world = map_xyz @ map_to_world_rotation.T + map_to_world_translation
    in_region = (
        (world[:, 0] >= region["min_x_m"])
        & (world[:, 0] <= region["max_x_m"])
        & (world[:, 1] >= region["min_y_m"])
        & (world[:, 1] <= region["max_y_m"])
    ).reshape(height, width)
    regional = grid[in_region]
    known = regional >= 0
    return {
        "width": width,
        "height": height,
        "resolution_m": resolution,
        "origin_m": [origin_x, origin_y],
        "total_cells": int(grid.size),
        "free_cells": int((grid == 0).sum()),
        "occupied_cells": int((grid == 100).sum()),
        "unknown_cells": int((grid == -1).sum()),
        "regional_cells": int(regional.size),
        "regional_known_cells": int(known.sum()),
        "regional_coverage_fraction": float(
            known.sum() / max(1, regional.size)
        ),
        "region_frame": "world after frozen no-scale rigid map/world alignment",
        "map_to_world_rotation": map_to_world_rotation.tolist(),
        "map_to_world_translation_m": map_to_world_translation.tolist(),
    }


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    MAP_DIRECTORY.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = FullMappingNode()
    phases = []
    interrupted = None
    try:
        node.wait_topics()
        node.publish((0.0, 0.0, 0.0))
        node.spin_for(0.5)
        node.reset_slam()
        node.spin_for(1.0, (0.0, 0.0, 0.0))
        route = []
        # The only physically proven clear corridor is the red-side start lane.
        # Forward/reverse cycles accumulate real distance while revisiting the
        # same observed structures; unverified ramps and tunnels are excluded.
        # Alignment feedback already advances the low-speed reverse before
        # timed sampling begins, so keep the timed rear-edge segment bounded.
        route.append(("BACK_TO_REGION_EDGE", (-0.40, 0.0, 0.0), 1.8))
        for cycle in range(6):
            route.extend(
                [
                    (f"C{cycle:02d}_SWEEP_FORWARD", (0.40, 0.0, 0.0), 8.8),
                    (f"C{cycle:02d}_SWEEP_REVERSE", (-0.40, 0.0, 0.0), 8.8),
                ]
            )
        for name, command, duration in route:
            prepare_start = time.monotonic()
            node.wait_alignment(command)
            preparation_wall_s = time.monotonic() - prepare_start
            samples = node.wait_sim_phase(duration, command)
            truth = np.asarray(
                [row["truth_position"] for row in samples], dtype=float
            )
            estimate = np.asarray(
                [row["slam_position"] for row in samples], dtype=float
            )
            times = np.asarray([row["sim_s"] for row in samples])
            dt = float(times[-1] - times[0]) if len(times) > 1 else 0.0
            path = float(
                np.sum(
                    np.linalg.norm(np.diff(truth[:, :2], axis=0), axis=1)
                )
            )
            occupancy = node.latest["status"].get("wheel_contacts", {})
            status = node.latest["status"]
            phase = {
                "name": name,
                "command": list(command),
                "preparation_wall_s": float(preparation_wall_s),
                "simulation_duration_s": dt,
                "truth_path_m": path,
                "truth_displacement_m": (
                    truth[-1, :2] - truth[0, :2]
                ).tolist(),
                "actual_average_speed_m_s": path / dt if dt > 0 else 0.0,
                "truth_bounds_m": {
                    "min": truth[:, :2].min(axis=0).tolist(),
                    "max": truth[:, :2].max(axis=0).tolist(),
                },
                "four_wheel_contact_fraction": float(
                    sum(
                        wheel_contact_observed(
                            {"wheel_contacts": row["status"].get(
                                "wheel_contacts", {}
                            )}
                        )
                        for row in samples
                    )
                    / len(samples)
                ),
                "slam_frames": int(
                    sum(
                        abs(row["slam_stamp_s"] - row["sim_s"]) <= 0.25
                        for row in samples
                    )
                ),
                "final_status": status,
                "trajectory_samples": samples,
            }
            phases.append(json_safe(phase))
            overall = np.vstack(truth)
            if (
                np.any(overall[:, 0] < 3.5)
                or np.any(overall[:, 0] > 5.8)
                or np.any(overall[:, 1] < -3.5)
                or np.any(overall[:, 1] > 0.5)
            ):
                node.publish((0.0, 0.0, 0.0))
                raise RuntimeError(f"safety corridor exceeded in {name}")
            (OUTPUT / "RESULT.partial.json").write_text(
                json.dumps(
                    {
                        "status": "V015_2_FULL_MAPPING_IN_PROGRESS",
                        "phases": phases,
                    },
                    indent=2,
                    allow_nan=False,
                )
                + "\n",
                encoding="utf-8",
            )
        node.wait_sim_phase(1.0, (0.0, 0.0, 0.0))
        occupancy_wait = time.monotonic() + 10.0
        while time.monotonic() < occupancy_wait and node.occupancy is None:
            node.publish((0.0, 0.0, 0.0))
            rclpy.spin_once(node, timeout_sec=0.05)
        saved = node.call_trigger(node.save_client)
        if not saved.success:
            raise RuntimeError(f"map save failed: {saved.message}")
    except KeyboardInterrupt as exc:
        if rclpy.ok():
            node.publish((0.0, 0.0, 0.0))
        interrupted = repr(exc)
    except Exception as exc:
        interrupted = repr(exc)
    finally:
        if rclpy.ok():
            node.publish((0.0, 0.0, 0.0))

    samples = [
        row for phase in phases for row in phase["trajectory_samples"]
    ]
    interpolate_history_at_samples(samples, node.slam_history)
    if len(samples) >= 20:
        # Keep only time-matched samples for evaluation.
        matched = [
            row
            for row in samples
            if row.get("slam_time_match_method")
            in {"OFFLINE_INTERPOLATED", "INTERPOLATED", "NEAREST"}
            and abs(row["slam_stamp_s"] - row["sim_s"]) <= 0.25
        ]
        estimated = np.asarray(
            [row["slam_position"] for row in matched], dtype=float
        )
        truth = np.asarray(
            [row["truth_position"] for row in matched], dtype=float
        )
        rotation, translation = rigid_align(estimated, truth)
        aligned = estimated @ rotation.T + translation
        errors = np.linalg.norm(aligned[:, :2] - truth[:, :2], axis=1)
        ate_rmse = float(np.sqrt(np.mean(errors**2)))
        ate_p95 = float(np.percentile(errors, 95))
        truth_path = float(
            sum(phase["truth_path_m"] for phase in phases)
        )
        estimate_path = float(
            np.sum(
                np.linalg.norm(
                    np.diff(estimated[:, :2], axis=0), axis=1
                )
            )
        )
    else:
        matched = []
        ate_rmse = None
        ate_p95 = None
        truth_path = float(sum(phase["truth_path_m"] for phase in phases))
        estimate_path = None
    occupancy_result = (
        occupancy_summary(
            node.occupancy,
            CRITERIA["full_field_mapping"]["evaluable_region"],
            rotation,
            translation,
        )
        if node.occupancy is not None and len(matched) >= 20
        else None
    )
    last_status = node.latest["status"]
    persisted_pose_graph = json.loads(
        (MAP_DIRECTORY / "pose_graph.json").read_text(encoding="utf-8")
    )
    pose_graph_edges = len(persisted_pose_graph.get("edges", []))
    pose_graph_optimizations = len(
        persisted_pose_graph.get("optimizations", [])
    )
    checks = {
        "true_path_30_to_60m": (
            CRITERIA["full_field_mapping"]["minimum_true_path_m"]
            <= truth_path
            <= CRITERIA["full_field_mapping"]["maximum_true_path_m"]
        ),
        "trajectory_time_match_at_least_95pct": (
            len(matched) / max(1, len(samples)) >= 0.95
        ),
        "ate_rmse_at_most_0p10": (
            ate_rmse is not None
            and ate_rmse
            <= CRITERIA["full_field_mapping"]["ate_rmse_max_m"]
        ),
        "regional_coverage_at_least_90pct": (
            occupancy_result is not None
            and occupancy_result["regional_coverage_fraction"]
            >= CRITERIA["full_field_mapping"]["known_cell_coverage_min"]
        ),
        "all_four_wheel_contact": all(
            phase["four_wheel_contact_fraction"]
            >= CRITERIA["motion"]["minimum_four_wheel_contact_fraction"]
            for phase in phases
        ),
        "pose_graph_optimized_history": pose_graph_optimizations > 0,
        "map_saved": (
            (MAP_DIRECTORY / "global_map.pcd").is_file()
            and (MAP_DIRECTORY / "pose_graph.json").is_file()
        ),
        "final_zero_command": last_status.get("command")
        == [0.0, 0.0, 0.0],
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-FULL-FIELD-MAPPING-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_2_FULL_FIELD_MAPPING_PASS"
            if interrupted is None and all(checks.values())
            else "V015_2_FULL_FIELD_MAPPING_FAIL"
        ),
        "scene": str(ROOT / "scenes/Sentry_V015_3_MAPPING_RMUL2027_3V3.usda"),
        "algorithm": "FRAME_LEVEL_LIDAR_ICP_IMU_WHEEL_WITH_SE2_POSE_GRAPH",
        "criteria": CRITERIA["full_field_mapping"],
        "interrupted": interrupted,
        "phase_count": len(phases),
        "sample_count": len(samples),
        "time_matched_samples": len(matched),
        "truth_path_m": truth_path,
        "slam_path_m": estimate_path,
        "ate_rmse_m": ate_rmse,
        "ate_p95_m": ate_p95,
        "occupancy": occupancy_result,
        "time_match_methods": {
            method: sum(
                row.get("slam_time_match_method") == method
                for row in samples
            )
            for method in sorted(
                {
                    str(row.get("slam_time_match_method"))
                    for row in samples
                }
            )
        },
        "pose_graph": {
            "edge_count": pose_graph_edges,
            "optimization_count": pose_graph_optimizations,
            "last_optimization": (
                persisted_pose_graph["optimizations"][-1]
                if persisted_pose_graph.get("optimizations")
                else None
            ),
            "source": "persisted pose_graph.json",
        },
        "map_directory": str(MAP_DIRECTORY),
        "phases": phases,
        "trajectory_samples": matched,
        "checks": checks,
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(json_safe(result), indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "status": result["status"],
                "truth_path_m": truth_path,
                "slam_path_m": estimate_path,
                "ate_rmse_m": ate_rmse,
                "coverage": (
                    occupancy_result["regional_coverage_fraction"]
                    if occupancy_result
                    else None
                ),
                "pose_graph_optimizations": pose_graph_optimizations,
                "checks": checks,
                "interrupted": interrupted,
            }
        )
    )
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    if result["status"].endswith("FAIL"):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
