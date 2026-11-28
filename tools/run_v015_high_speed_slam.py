#!/usr/bin/env python3
"""Run a bounded 0.5 m/s command while V015 localization remains active."""

from __future__ import annotations

import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from run_v015_mapping_route import (
    RouteNode,
    chassis_up,
    json_safe,
    wheel_contact_observed,
    yaw,
)


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v015_high_speed"


class HighSpeedNode(RouteNode):
    def __init__(self):
        super().__init__()
        self.reset_client = self.create_client(Trigger, "/sentry/slam/reset")
        self.yaw_publisher = self.create_publisher(
            Float64, "/sentry/gimbal_yaw_cmd", 10
        )
        self.pitch_publisher = self.create_publisher(
            Float64, "/sentry/gimbal_pitch_cmd", 10
        )

    def publish(self, command):
        super().publish(command)
        self.yaw_publisher.publish(Float64(data=0.0))
        self.pitch_publisher.publish(Float64(data=0.0))

    def reset_slam(self):
        if not self.reset_client.wait_for_service(timeout_sec=20.0):
            raise RuntimeError("SLAM reset service unavailable")
        future = self.reset_client.call_async(Trigger.Request())
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done() or future.result() is None:
            raise RuntimeError("SLAM reset service timed out")
        if not future.result().success:
            raise RuntimeError(f"SLAM reset failed: {future.result().message}")


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = HighSpeedNode()
    try:
        node.wait_topics()
        node.publish((0.0, 0.0, 0.0))
        node.reset_slam()
        node.spin_for(1.0, (0.0, 0.0, 0.0))
        command = (0.5, 0.0, 0.0)
        node.wait_alignment(command)
        samples = node.wait_sim_phase(2.5, command)
        motion_end_position = np.asarray(
            samples[-1]["truth_position"], dtype=float
        )
        stop_samples = node.wait_sim_phase(2.5, (0.0, 0.0, 0.0))
        stop_end_position = np.asarray(
            stop_samples[-1]["truth_position"], dtype=float
        )
        truth = np.asarray(
            [sample["truth_position"] for sample in samples], dtype=float
        )
        estimated = np.asarray(
            [sample["slam_position"] for sample in samples], dtype=float
        )
        times = np.asarray([sample["sim_s"] for sample in samples], dtype=float)
        dt = float(times[-1] - times[0])
        sample_dt = np.diff(times)
        sample_steps = np.linalg.norm(np.diff(truth[:, :2], axis=0), axis=1)
        valid_sample_dt = sample_dt > 1.0e-6
        sample_speeds = (
            sample_steps[valid_sample_dt] / sample_dt[valid_sample_dt]
        )
        truth_path = float(
            np.sum(np.linalg.norm(np.diff(truth[:, :2], axis=0), axis=1))
        )
        estimated_path = float(
            np.sum(
                np.linalg.norm(np.diff(estimated[:, :2], axis=0), axis=1)
            )
        )
        truth_delta = truth[-1, :2] - truth[0, :2]
        estimated_delta = estimated[-1, :2] - estimated[0, :2]
        # The accepted SLAM map has an arbitrary initial planar orientation.
        # For this straight segment, compare scale-free displacement magnitude
        # and traveled path rather than subtracting unaligned world/map axes.
        displacement_error = abs(
            float(np.linalg.norm(truth_delta))
            - float(np.linalg.norm(estimated_delta))
        )
        path_length_error = abs(truth_path - estimated_path)
        scale_ratio = (
            float(np.linalg.norm(estimated_delta))
            / max(float(np.linalg.norm(truth_delta)), 1.0e-9)
        )
        contacts = [
            wheel_contact_observed(sample["status"])
            for sample in samples
        ]
        average_speed = truth_path / dt if dt > 0.0 else 0.0
        relative_time = times - times[0]
        steady_mask = (relative_time >= 0.6) & (relative_time <= dt - 0.15)
        if np.count_nonzero(steady_mask) >= 2:
            steady_positions = truth[steady_mask, :2]
            steady_times = times[steady_mask]
            steady_path = float(
                np.sum(
                    np.linalg.norm(
                        np.diff(steady_positions, axis=0), axis=1
                    )
                )
            )
            steady_dt = float(steady_times[-1] - steady_times[0])
            steady_speed = steady_path / steady_dt if steady_dt > 0 else 0.0
        else:
            steady_speed = 0.0
        final_status = node.latest["status"]
        acceleration_time_s = None
        for index, speed in enumerate(sample_speeds):
            if speed >= 0.45:
                acceleration_time_s = float(times[index + 1] - times[0])
                break
        wheel_speed_peak = max(
            abs(float(value))
            for sample in samples
            for value in sample["status"]
            .get("wheel_actual_rad_s", {})
            .values()
        )
        max_tilt_rad = max(
            math.acos(
                max(
                    -1.0,
                    min(
                        1.0,
                        float(
                            chassis_up(
                                sample["truth_quaternion_xyzw"]
                            )[2]
                        ),
                    ),
                )
            )
            for sample in samples
        )
        stop_distance_m = float(
            np.linalg.norm(stop_end_position[:2] - motion_end_position[:2])
        )
        checks = {
            "truth_speed_at_least_0p45": steady_speed >= 0.45,
            "truth_path_at_least_0p4": truth_path >= 0.40,
            "slam_output_available": estimated_path > 0.20,
            "translation_consistency_below_0p15": displacement_error <= 0.15,
            "wheel_contact_fraction_above_0p75": (
                sum(contacts) / len(contacts) if contacts else 0.0
            )
            > 0.75,
            "final_zero_command": (
                final_status.get("command") == [0.0, 0.0, 0.0]
                and final_status.get("wheel_target_rad_s", {})
                and all(
                    abs(float(value)) < 1.0e-6
                    for value in final_status["wheel_target_rad_s"].values()
                )
            ),
            "acceleration_observed": acceleration_time_s is not None,
            "stop_distance_below_analytic_envelope_0p40": (
                stop_distance_m <= 0.40
            ),
        }
        result = {
            "schema": "S-ROS-FUSION-01-V015-3-HIGH-SPEED-001",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "status": (
                "V015_0P5_MPS_SLAM_PASS"
                if all(checks.values())
                else "V015_0P5_MPS_SLAM_FAIL"
            ),
            "checks": checks,
            "command_m_s": 0.5,
            "simulation_duration_s": dt,
            "truth_path_m": truth_path,
            "truth_average_speed_m_s": average_speed,
            "truth_steady_speed_m_s": steady_speed,
            "truth_peak_speed_m_s": (
                float(np.max(sample_speeds))
                if len(sample_speeds)
                else None
            ),
            "truth_peak_speed_p95_m_s": (
                float(np.percentile(sample_speeds, 95))
                if len(sample_speeds)
                else None
            ),
            "acceleration_time_s": acceleration_time_s,
            "stop_distance_m": stop_distance_m,
            "stop_distance_envelope_m": 0.40,
            "stop_distance_envelope_basis": (
                "0.2 s command latency at 0.5 m/s plus wheel-limited "
                "braking from 10.5 rad/s to zero, rounded upward"
            ),
            "peak_wheel_speed_rad_s": wheel_speed_peak,
            "max_tilt_rad": max_tilt_rad,
            "slam_path_m": estimated_path,
            "truth_displacement_m": truth_delta.tolist(),
            "slam_displacement_m": estimated_delta.tolist(),
            "translation_consistency_error_m": displacement_error,
            "path_length_error_m": path_length_error,
            "distance_scale_ratio": scale_ratio,
            "heading_evaluation": (
                "NOT_APPLICABLE_WITHOUT_INDEPENDENT_MAP_TO_WORLD_INITIAL_ALIGNMENT"
            ),
            "four_wheel_contact_fraction": (
                sum(contacts) / len(contacts) if contacts else 0.0
            ),
            "final_status": final_status,
        }
        (OUTPUT / "RESULT.json").write_text(
            json.dumps(json_safe(result), indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        print(
            json.dumps(
                {
                    "status": result["status"],
                    "truth_speed_m_s": average_speed,
                    "truth_steady_speed_m_s": steady_speed,
                    "truth_path_m": truth_path,
                    "translation_error_m": displacement_error,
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
