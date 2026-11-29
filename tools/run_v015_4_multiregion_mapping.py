#!/usr/bin/env python3
"""Bounded V015.4 three-lane real-PhysX mapping experiment."""

from __future__ import annotations

import json
import math
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from rclpy.parameter import Parameter

from run_v015_2_full_mapping import (
    FullMappingNode,
    occupancy_summary,
    rigid_align,
)
from run_v015_mapping_route import json_safe, interpolate_history_at_samples
from run_provenance import begin_run, finish_run
from safety_state_machine import (
    SafetyLimits,
    SafetyObservation,
    SafetyStateMachine,
)


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/multi_region_mapping"
MAP_DIRECTORY = ROOT / "maps/rmul2027_3v3_v015_4_candidate"
FORMAL_MAP = ROOT / "maps/rmul2027_3v3_v015_3"
CRITERIA = json.loads(
    (ROOT / "config/V015_2_ACCEPTANCE_CRITERIA.json").read_text(
        encoding="utf-8"
    )
)
RUNTIME_CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(
        encoding="utf-8"
    )
)


def hash_file(path):
    import hashlib

    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    MAP_DIRECTORY.mkdir(parents=True, exist_ok=True)
    run_directory = begin_run(
        OUTPUT,
        "multi_region_mapping",
        [
            ROOT / "ros2_ws/src/sentry_slam/sentry_slam",
            ROOT / "ros2_ws/src/sentry_slam/config/slam.yaml",
            ROOT / "config/S_ROS_FUSION_01_V014_2.json",
            ROOT / "config/V015_2_ACCEPTANCE_CRITERIA.json",
            ROOT / "config/camera_intrinsics_opencalib_sim.yaml",
            ROOT / "config/lidar_camera_extrinsics_opencalib_sim.yaml",
            ROOT / "scenes/Sentry_V015_3_MAPPING_RMUL2027_3V3.usda",
            ROOT / "tools/run_v015_4_multiregion_mapping.py",
            ROOT / "tools/run_v015_2_full_mapping.py",
            ROOT / "tools/run_v015_mapping_route.py",
            ROOT / "tools/evaluate_v015_route_result.py",
            ROOT / "tools/safety_state_machine.py",
        ],
        {
            "map_directory": str(MAP_DIRECTORY),
            "criteria": CRITERIA,
            "runtime_control": RUNTIME_CONFIG["control"],
            "safety_corridor_m": {
                "min_x": 3.5,
                "max_x": 5.8,
                "min_y": -3.5,
                "max_y": 0.5,
            },
        },
    )
    formal_before = {
        name: hash_file(FORMAL_MAP / name)
        for name in ("keyframes/keyframes.json", "pose_graph.json")
    }
    rclpy.init()
    node = FullMappingNode()
    safety = SafetyStateMachine(
        SafetyLimits(
            min_x_m=3.5,
            max_x_m=5.8,
            min_y_m=-3.5,
            max_y_m=0.5,
            command_timeout_s=float(
                RUNTIME_CONFIG["control"]["command_timeout_s"]
            ),
            maximum_planar_speed_m_s=0.65,
        )
    )
    phases = []
    interrupted = None
    save_message = None
    try:
        node.wait_topics()
        for name, value in (
            ("map_directory", str(MAP_DIRECTORY)),
            ("pose_graph_optimize_online", "false"),
        ):
            completed = subprocess.run(
                ["ros2", "param", "set", "/sentry_slam", name, value],
                text=True,
                capture_output=True,
                check=False,
            )
            if completed.returncode != 0:
                raise RuntimeError(
                    f"cannot set SLAM parameter {name}: "
                    f"{completed.stdout}\n{completed.stderr}"
                )
        node.publish((0.0, 0.0, 0.0))
        node.spin_for(0.5)
        node.reset_slam()
        node.spin_for(0.8)
        safety.start()
        route = [("SAFE_BACK_EDGE", (-0.35, 0.0, 0.0), 1.5)]
        route.append(("SHIFT_TO_RIGHT_LANE", (0.0, -0.30, 0.0), 2.0))
        for lane in range(3):
            for cycle in range(2):
                route.append(
                    (
                        f"LANE{lane}_SWEEP_FORWARD_{cycle}",
                        (0.40, 0.0, 0.0),
                        8.4,
                    )
                )
                route.append(
                    (
                        f"LANE{lane}_SWEEP_REVERSE_{cycle}",
                        (-0.40, 0.0, 0.0),
                        8.4,
                    )
                )
            if lane < 2:
                route.append(
                    (
                        f"SHIFT_LEFT_FROM_LANE{lane}",
                        (0.0, 0.30, 0.0),
                        2.0,
                    )
                )
        for name, command, duration in route:
            node.wait_alignment(command)

            def abort_for_safety(decision):
                node.publish((0.0, 0.0, 0.0))
                raise RuntimeError(
                    f"real-time safety abort in {name}: {decision.reason}"
                )

            def check_sample(sample):
                status = sample["status"]
                targets = status.get("wheel_target_rad_s", {})
                truth_velocity = node.latest["truth"].twist.twist
                status_time = status.get("simulation_time_s")
                status_age = (
                    math.inf
                    if status_time is None
                    else max(0.0, float(sample["sim_s"]) - float(status_time))
                )
                decision = safety.observe(
                    SafetyObservation(
                        sim_time_s=float(sample["sim_s"]),
                        x_m=float(sample["truth_position"][0]),
                        y_m=float(sample["truth_position"][1]),
                        planar_speed_m_s=float(
                            np.hypot(
                                truth_velocity.linear.x,
                                truth_velocity.linear.y,
                            )
                        ),
                        command_age_s=0.0,
                        wheel_targets=tuple(
                            float(value) for value in targets.values()
                        ),
                        communication_ok=all(
                            node.latest[key] is not None
                            for key in node.required_topics
                        ),
                        control_status_age_s=status_age,
                    )
                )
                if decision.action == "PUBLISH_ZERO_AND_ABORT":
                    abort_for_safety(decision)

            def check_watchdog(silence_s, current_sim_s):
                del current_sim_s
                now = time.monotonic()
                decision = safety.watchdog(now, now - silence_s)
                if decision.action == "PUBLISH_ZERO_AND_ABORT":
                    abort_for_safety(decision)

            samples = node.wait_sim_phase(
                duration,
                command,
                sample_callback=check_sample,
                watchdog_callback=check_watchdog,
            )
            truth = np.asarray(
                [row["truth_position"] for row in samples], dtype=float
            )
            path = float(
                np.sum(
                    np.linalg.norm(np.diff(truth[:, :2], axis=0), axis=1)
                )
            )
            phase = {
                "name": name,
                "command": list(command),
                "simulation_duration_s": float(
                    samples[-1]["sim_s"] - samples[0]["sim_s"]
                ),
                "truth_path_m": path,
                "truth_bounds_m": {
                    "min": truth[:, :2].min(axis=0).tolist(),
                    "max": truth[:, :2].max(axis=0).tolist(),
                },
                "four_wheel_contact_fraction": float(
                    sum(
                        len(
                            row["status"].get("wheel_contacts", {})
                        )
                        == 4
                        and all(
                            contact.get("in_contact", False)
                            for contact in row["status"][
                                "wheel_contacts"
                            ].values()
                        )
                        for row in samples
                    )
                    / len(samples)
                ),
                "trajectory_samples": samples,
            }
            phases.append(json_safe(phase))
            (run_directory / "RESULT.partial.json").write_text(
                json.dumps(
                    {
                        "status": "V015_4_MULTIREGION_IN_PROGRESS",
                        "phases": phases,
                    },
                    indent=2,
                    allow_nan=False,
                )
                + "\n",
                encoding="utf-8",
            )
            if (
                truth[:, 0].min() < 3.5
                or truth[:, 0].max() > 5.8
                or truth[:, 1].min() < -3.5
                or truth[:, 1].max() > 0.5
            ):
                node.publish((0.0, 0.0, 0.0))
                raise RuntimeError(f"safety corridor exceeded in {name}")
        node.wait_sim_phase(1.0, (0.0, 0.0, 0.0))
        saved = node.call_trigger(node.save_client)
        save_message = saved.message
        if not saved.success:
            raise RuntimeError(f"map save failed: {saved.message}")
    except Exception as exc:
        interrupted = repr(exc)
    finally:
        if rclpy.ok():
            node.publish((0.0, 0.0, 0.0))

    samples = [
        row for phase in phases for row in phase["trajectory_samples"]
    ]
    interpolate_history_at_samples(samples, node.slam_history)
    matched = [
        row
        for row in samples
        if row.get("slam_time_match_method")
        in {"OFFLINE_INTERPOLATED", "INTERPOLATED", "NEAREST"}
        and abs(row["slam_stamp_s"] - row["sim_s"]) <= 0.25
    ]
    rotation = np.eye(3)
    translation = np.zeros(3)
    ate = p95 = None
    if len(matched) >= 20:
        estimated = np.asarray(
            [row["slam_position"] for row in matched], dtype=float
        )
        truth = np.asarray(
            [row["truth_position"] for row in matched], dtype=float
        )
        rotation, translation = rigid_align(estimated, truth)
        aligned = estimated @ rotation.T + translation
        errors = np.linalg.norm(aligned[:, :2] - truth[:, :2], axis=1)
        ate = float(np.sqrt(np.mean(errors**2)))
        p95 = float(np.percentile(errors, 95))
    occupancy = (
        occupancy_summary(
            node.occupancy,
            CRITERIA["full_field_mapping"]["evaluable_region"],
            rotation,
            translation,
        )
        if node.occupancy is not None and len(matched) >= 20
        else None
    )
    truth_path = float(sum(row["truth_path_m"] for row in phases))
    target = np.asarray(
        [
            row["truth_position"][:2]
            for phase in phases
            for row in phase["trajectory_samples"]
        ]
    )
    lane_spans = {
        "x_m": float(np.ptp(target[:, 0])) if len(target) else 0.0,
        "y_m": float(np.ptp(target[:, 1])) if len(target) else 0.0,
    }
    formal_after = {
        name: hash_file(FORMAL_MAP / name)
        for name in ("keyframes/keyframes.json", "pose_graph.json")
    }
    graph_path = MAP_DIRECTORY / "pose_graph.json"
    graph = (
        json.loads(graph_path.read_text(encoding="utf-8"))
        if graph_path.is_file()
        else {}
    )
    checks = {
        "path_30_to_60m": 30.0 <= truth_path <= 60.0,
        "multiple_lanes_over_0p8m_x": lane_spans["x_m"] >= 0.8,
        "time_match_95pct": len(matched) / max(1, len(samples)) >= 0.95,
        "ate_0p10m": ate is not None and ate <= 0.10,
        "coverage_90pct": (
            occupancy is not None
            and occupancy["regional_coverage_fraction"] >= 0.90
        ),
        "pose_graph_historical_optimization": len(
            graph.get("optimizations", [])
        )
        > 0,
        "formal_map_unchanged": formal_before == formal_after,
        "completed_without_safety_interrupt": interrupted is None,
    }
    result = {
        "schema": "TAIHE-SENTRY-V0154-MULTI-REGION-MAPPING-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_4_MULTI_REGION_MAPPING_PASS"
            if all(checks.values())
            else "V015_4_MULTI_REGION_MAPPING_FAIL"
        ),
        "interrupted": interrupted,
        "truth_path_m": truth_path,
        "lane_spans": lane_spans,
        "samples": len(samples),
        "time_matched_samples": len(matched),
        "ate_rmse_m": ate,
        "ate_p95_m": p95,
        "occupancy": occupancy,
        "pose_graph": {
            "edges": len(graph.get("edges", [])),
            "optimizations": len(graph.get("optimizations", [])),
        },
        "formal_map_before": formal_before,
        "formal_map_after": formal_after,
        "candidate_map": str(MAP_DIRECTORY),
        "save_message": save_message,
        "checks": checks,
        "phases": phases,
    }
    finish_run(
        run_directory,
        json_safe(result),
        result["status"],
        failure_reason=interrupted,
    )
    print(
        json.dumps(
            {
                key: result[key]
                for key in (
                    "status",
                    "interrupted",
                    "truth_path_m",
                    "lane_spans",
                    "time_matched_samples",
                    "samples",
                    "ate_rmse_m",
                    "occupancy",
                    "pose_graph",
                    "checks",
                )
            },
            indent=2,
            allow_nan=False,
        )
    )
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
