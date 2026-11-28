#!/usr/bin/env python3
"""Run real in-place and composite motion through the V015.2 SLAM stack."""

from __future__ import annotations

import json
import math
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy

from run_v015_mapping_route import (
    RouteNode,
    chassis_up,
    json_safe,
    wheel_contact_observed,
    yaw,
)


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v015_2_slam_motion_matrix"


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = RouteNode()
    phases = []
    try:
        node.wait_topics()
        node.publish((0.0, 0.0, 0.0))
        node.reset_slam()
        node.spin_for(1.0, (0.0, 0.0, 0.0))
        commands = (
            ("START_HOLD", (0.0, 0.0, 0.0), 0.6),
            ("FORWARD_0P5", (0.5, 0.0, 0.0), 1.6),
            ("STOP_AFTER_FORWARD", (0.0, 0.0, 0.0), 0.5),
            ("LATERAL_0P3", (0.0, 0.3, 0.0), 1.0),
            ("STOP_AFTER_LATERAL", (0.0, 0.0, 0.0), 0.5),
            ("ROTATE_IN_PLACE", (0.0, 0.0, 0.25), 1.2),
            ("STOP_AFTER_ROTATION", (0.0, 0.0, 0.0), 0.5),
            ("COMPOSITE_MOTION", (0.25, 0.0, 0.15), 0.9),
            ("FINAL_STOP", (0.0, 0.0, 0.0), 0.8),
        )
        for name, command, duration in commands:
            node.wait_alignment(command)
            samples = node.wait_sim_phase(duration, command)
            truth = np.asarray(
                [row["truth_position"] for row in samples], dtype=float
            )
            estimate = np.asarray(
                [row["slam_position"] for row in samples], dtype=float
            )
            times = np.asarray([row["sim_s"] for row in samples])
            dt = float(times[-1] - times[0])
            truth_path = float(
                np.sum(np.linalg.norm(np.diff(truth[:, :2], axis=0), axis=1))
            )
            estimate_path = float(
                np.sum(
                    np.linalg.norm(
                        np.diff(estimate[:, :2], axis=0), axis=1
                    )
                )
            )
            contacts = [
                wheel_contact_observed(row["status"]) for row in samples
            ]
            tilts = [
                math.acos(
                    max(
                        -1.0,
                        min(
                            1.0,
                            float(
                                chassis_up(
                                    row["truth_quaternion_xyzw"]
                                )[2]
                            ),
                        ),
                    )
                )
                for row in samples
            ]
            yaw_delta = math.atan2(
                math.sin(
                    yaw(samples[-1]["truth_quaternion_xyzw"])
                    - yaw(samples[0]["truth_quaternion_xyzw"])
                ),
                math.cos(
                    yaw(samples[-1]["truth_quaternion_xyzw"])
                    - yaw(samples[0]["truth_quaternion_xyzw"])
                ),
            )
            phases.append(
                json_safe(
                    {
                        "name": name,
                        "command": list(command),
                        "simulation_duration_s": dt,
                        "truth_path_m": truth_path,
                        "slam_path_m": estimate_path,
                        "truth_displacement_m": (
                            truth[-1, :2] - truth[0, :2]
                        ).tolist(),
                        "slam_displacement_m": (
                            estimate[-1, :2] - estimate[0, :2]
                        ).tolist(),
                        "truth_yaw_delta_rad": yaw_delta,
                        "four_wheel_contact_fraction": (
                            sum(contacts) / len(contacts)
                        ),
                        "max_tilt_rad": max(tilts),
                        "min_position_xy_m": truth[:, :2].min(axis=0).tolist(),
                        "max_position_xy_m": truth[:, :2].max(axis=0).tolist(),
                        "sample_count": len(samples),
                        "trajectory_samples": samples,
                    }
                )
            )
            node.publish((0.0, 0.0, 0.0))
        by_name = {phase["name"]: phase for phase in phases}
        all_phases = list(by_name.values())
        checks = {
            "forward_0p5_observed": (
                by_name["FORWARD_0P5"]["truth_path_m"] >= 0.4
            ),
            "lateral_observed": (
                by_name["LATERAL_0P3"]["truth_path_m"] >= 0.12
            ),
            "in_place_rotation_observed": (
                abs(by_name["ROTATE_IN_PLACE"]["truth_yaw_delta_rad"])
                >= 0.12
            ),
            "composite_motion_observed": (
                by_name["COMPOSITE_MOTION"]["truth_path_m"] >= 0.12
                and abs(
                    by_name["COMPOSITE_MOTION"]["truth_yaw_delta_rad"]
                )
                >= 0.05
            ),
            "slam_output_continuous": all(
                phase["sample_count"] > 0 for phase in all_phases
            ),
            "all_four_wheel_contact": all(
                phase["four_wheel_contact_fraction"] >= 0.75
                for phase in all_phases
            ),
            "upright": max(
                phase["max_tilt_rad"] for phase in all_phases
            )
            < math.radians(5.0),
            "inside_field": all(
                -6.15 < phase["min_position_xy_m"][0]
                and phase["max_position_xy_m"][0] < 6.15
                and -4.15 < phase["min_position_xy_m"][1]
                and phase["max_position_xy_m"][1] < 4.15
                for phase in all_phases
            ),
            "final_zero_command": (
                node.latest["status"].get("command") == [0.0, 0.0, 0.0]
            ),
        }
        result = {
            "schema": "S-ROS-FUSION-01-V015-3-SLAM-MOTION-MATRIX-001",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "status": (
                "V015_2_SLAM_MOTION_MATRIX_PASS"
                if all(checks.values())
                else "V015_2_SLAM_MOTION_MATRIX_FAIL"
            ),
            "checks": checks,
            "phases": all_phases,
            "topic_counts": node.counts,
        }
        (OUTPUT / "RESULT.json").write_text(
            json.dumps(json_safe(result), indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        print(
            json.dumps(
                {
                    "status": result["status"],
                    "checks": checks,
                    "phases": len(phases),
                }
            )
        )
        if not all(checks.values()):
            raise SystemExit(1)
    finally:
        node.publish((0.0, 0.0, 0.0))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
