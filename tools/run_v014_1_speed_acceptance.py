#!/usr/bin/env python3
"""Measure V014.1 four-swerve speed from PhysX ground-truth motion."""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String


ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/v014_1_speed"
SPEEDS = (0.20, 0.30, 0.40, 0.50)
STEADY_TARGET_LOW = 0.45
STEADY_TARGET_HIGH = 0.55


def stamp_seconds(message) -> float:
    return (
        float(message.header.stamp.sec)
        + float(message.header.stamp.nanosec) * 1.0e-9
    )


def pose_xy(message) -> np.ndarray:
    return np.array(
        [
            float(message.pose.pose.position.x),
            float(message.pose.pose.position.y),
            float(message.pose.pose.position.z),
        ],
        dtype=float,
    )


def quaternion(message) -> np.ndarray:
    value = message.pose.pose.orientation
    return np.array([value.x, value.y, value.z, value.w], dtype=float)


def chassis_up(quat: np.ndarray) -> np.ndarray:
    q = np.asarray(quat, dtype=float)
    q /= np.linalg.norm(q)
    local_up = np.array([0.0, -1.0, 0.0], dtype=float)
    qv = q[:3]
    t = 2.0 * np.cross(qv, local_up)
    return local_up + q[3] * t + np.cross(qv, t)


def run_gui_script(name: str, timeout: float = 45.0) -> dict:
    command = [
        sys.executable,
        str(ROOT / "tools/gui_link.py"),
        "run-file",
        "--file",
        str(ROOT / "tools" / name),
        "--allow-remote-exec",
        "--timeout",
        str(timeout),
    ]
    completed = subprocess.run(
        command,
        cwd=ROOT,
        text=True,
        capture_output=True,
        timeout=timeout + 15.0,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"{name} failed: {completed.stdout}\n{completed.stderr}"
        )
    return {
        "command": command,
        "stdout": completed.stdout,
        "stderr": completed.stderr,
    }


def finite_or_none(value):
    if value is None:
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--speeds",
        type=float,
        nargs="+",
        default=list(SPEEDS),
    )
    parser.add_argument("--run-seconds", type=float, default=4.5)
    parser.add_argument("--settle-seconds", type=float, default=1.25)
    args = parser.parse_args()

    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=None)
    node = rclpy.create_node(
        "v014_1_speed_acceptance",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    latest = {
        "joint": None,
        "odom": None,
        "truth": None,
        "status": None,
        "physx": None,
    }
    counts = {key: 0 for key in latest}

    def update(key, message):
        latest[key] = message
        counts[key] += 1

    node.create_subscription(
        JointState,
        CONFIG["ros2"]["joint_states_topic"],
        lambda message: update("joint", message),
        30,
    )
    node.create_subscription(
        Odometry,
        CONFIG["ros2"]["wheel_odom_topic"],
        lambda message: update("odom", message),
        30,
    )
    node.create_subscription(
        Odometry,
        CONFIG["ros2"]["ground_truth_odom_topic"],
        lambda message: update("truth", message),
        30,
    )
    node.create_subscription(
        String,
        CONFIG["ros2"]["control_status_topic"],
        lambda message: update("status", json.loads(message.data)),
        30,
    )
    node.create_subscription(
        TwistStamped,
        "/sentry/physx/root_twist",
        lambda message: update("physx", message),
        30,
    )
    command_publisher = node.create_publisher(
        Twist, CONFIG["control"]["command_topic"], 30
    )
    estop_publisher = node.create_publisher(
        Bool, CONFIG["control"]["emergency_stop_topic"], 30
    )

    def publish(vx=0.0, vy=0.0, wz=0.0):
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(wz)
        command_publisher.publish(message)

    def spin_for(seconds: float, command=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if command is not None:
                publish(*command)
            rclpy.spin_once(node, timeout_sec=0.01)

    def wait_for_sim_epoch(old_stamp: float, timeout: float = 20.0):
        deadline = time.monotonic() + timeout
        observed_rollback = False
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if all(latest[key] is not None for key in latest):
                current = stamp_seconds(latest["truth"])
                if current < old_stamp - 0.05:
                    observed_rollback = True
                if observed_rollback and current >= 0.25:
                    return current
                if old_stamp < 0.25 and current >= 0.25:
                    return current
        raise RuntimeError("timed out waiting for a fresh Play epoch")

    def reset_and_play() -> None:
        old_stamp = (
            stamp_seconds(latest["truth"]) if latest["truth"] is not None else -1.0
        )
        publish(0.0, 0.0, 0.0)
        spin_for(0.25)
        run_gui_script("stop_v014_timeline.py")
        spin_for(2.0)
        run_gui_script("play_v014_timeline.py")
        wait_for_sim_epoch(old_stamp)
        # Clear commands and let the control runtime initialize its articulation.
        reset_deadline = time.monotonic() + 20.0
        while time.monotonic() < reset_deadline:
            publish(0.0, 0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
            status = latest.get("status") or {}
            contacts = status.get("wheel_contacts") or {}
            if (
                latest.get("truth") is not None
                and (
                    stamp_seconds(latest["truth"]) < old_stamp - 0.25
                    or (
                        old_stamp < 1.0
                        and stamp_seconds(latest["truth"]) > 0.25
                    )
                )
                and len(contacts) == 4
            ):
                break
        spin_for(0.5, (0.0, 0.0, 0.0))

    def record_stage(target: float) -> dict:
        align_start = stamp_seconds(latest["truth"])
        deadline = time.monotonic() + 90.0
        while time.monotonic() < deadline:
            publish(target, 0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
            status = latest["status"]
            if (
                bool(status.get("alignment_ready", False))
                and any(
                    abs(float(value)) > 1.0e-4
                    for value in status.get("wheel_target_rad_s", {}).values()
                )
            ):
                break
            if stamp_seconds(latest["truth"]) - align_start >= 15.0:
                raise RuntimeError(
                    f"steering did not align for target {target}"
                )
        else:
            raise RuntimeError("timed out waiting for alignment")
        start_truth = latest["truth"]
        start_stamp = stamp_seconds(start_truth)
        samples = []
        last_sample_stamp = -math.inf
        command_start_wall = time.monotonic()
        wall_budget = max(90.0, args.run_seconds * 45.0 + 20.0)
        while time.monotonic() - command_start_wall < wall_budget:
            publish(target, 0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.01)
            truth = latest["truth"]
            joint = latest["joint"]
            odom = latest["odom"]
            status = latest["status"]
            physx_message = latest["physx"]
            current_stamp = stamp_seconds(truth)
            if current_stamp - start_stamp >= args.run_seconds:
                break
            if current_stamp <= last_sample_stamp + 1.0e-7:
                continue
            last_sample_stamp = current_stamp
            samples.append(
                {
                    "sim_s": current_stamp,
                    "relative_s": current_stamp - start_stamp,
                    "position": pose_xy(truth).tolist(),
                    "orientation_wxyz": quaternion(truth).tolist(),
                    "chassis_up_world": chassis_up(quaternion(truth)).tolist(),
                    "odom_twist": [
                        float(odom.twist.twist.linear.x),
                        float(odom.twist.twist.linear.y),
                        float(odom.twist.twist.angular.z),
                    ],
                    "truth_twist": [
                        float(truth.twist.twist.linear.x),
                        float(truth.twist.twist.linear.y),
                        float(truth.twist.twist.angular.z),
                    ],
                    "physx_root_twist": (
                        [
                            float(physx_message.twist.linear.x),
                            float(physx_message.twist.linear.y),
                            float(physx_message.twist.linear.z),
                            float(physx_message.twist.angular.x),
                            float(physx_message.twist.angular.y),
                            float(physx_message.twist.angular.z),
                        ]
                        if physx_message is not None
                        else None
                    ),
                    "wheel_velocity": {
                        name: float(value)
                        for name, value in zip(
                            joint.name, joint.velocity, strict=True
                        )
                        if name.startswith("wheel_")
                    },
                    "steer_position": {
                        name: float(value)
                        for name, value in zip(
                            joint.name, joint.position, strict=True
                        )
                        if name.startswith("steer_")
                    },
                    "status": {
                        "state": status.get("state"),
                        "wheel_targets": status.get("wheel_target_rad_s", {}),
                        "contacts": status.get("wheel_contacts", {}),
                        "steer_actual": status.get("steer_actual_rad", {}),
                        "steer_target": status.get("steer_target_rad", {}),
                        "alignment_error": status.get(
                            "steer_alignment_error_rad", {}
                        ),
                        "alignment_ready": status.get("alignment_ready"),
                        "clamped_applied_twist": status.get(
                            "clamped_applied_twist"
                        ),
                    },
                }
            )

        stop_start_truth = latest["truth"]
        stop_start = pose_xy(stop_start_truth)
        stop_start_stamp = stamp_seconds(stop_start_truth)
        stop_samples = []
        stopped_since = None
        stop_deadline = time.monotonic() + 8.0
        while time.monotonic() < stop_deadline:
            publish(0.0, 0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.01)
            truth = latest["truth"]
            stop_samples.append(
                {
                    "sim_s": stamp_seconds(truth),
                    "position": pose_xy(truth).tolist(),
                }
            )
            if len(stop_samples) >= 2:
                dt = stop_samples[-1]["sim_s"] - stop_samples[-2]["sim_s"]
                if dt > 1.0e-6:
                    speed = (
                        np.linalg.norm(
                            np.asarray(stop_samples[-1]["position"][:2])
                            - np.asarray(stop_samples[-2]["position"][:2])
                        )
                        / dt
                    )
                    if speed < 0.02:
                        stopped_since = stopped_since or time.monotonic()
                        if time.monotonic() - stopped_since >= 0.5:
                            break
                    else:
                        stopped_since = None

        positions = np.asarray([row["position"] for row in samples])
        times = np.asarray([row["sim_s"] for row in samples])
        velocities = np.zeros((len(samples), 3), dtype=float)
        for index in range(2, len(samples)):
            dt = times[index - 1] - times[index - 2]
            if dt > 1.0e-6:
                delta = positions[index - 1, :2] - positions[index - 2, :2]
                velocities[index] = [delta[0] / dt, delta[1] / dt, 0.0]
        planar_speeds = np.linalg.norm(velocities[:, :2], axis=1)
        steady_mask = (
            (np.asarray([row["relative_s"] for row in samples]) >= args.settle_seconds)
            & np.isfinite(planar_speeds)
            & (planar_speeds > 0.0)
        )
        steady = planar_speeds[steady_mask]
        steady_mean = float(np.mean(steady)) if steady.size else 0.0
        steady_peak = float(np.max(steady)) if steady.size else 0.0
        acceleration_samples = np.flatnonzero(planar_speeds >= target * 0.95)
        acceleration_time = (
            float(
                samples[int(acceleration_samples[0])]["relative_s"]
            )
            if acceleration_samples.size
            else None
        )
        stop_end = pose_xy(latest["truth"])
        stop_distance = float(np.linalg.norm(stop_end[:2] - stop_start[:2]))
        tilt = np.asarray(
            [math.acos(max(-1.0, min(1.0, row["chassis_up_world"][2])))
             for row in samples]
        )
        contacts_ok = [
            len(row["status"]["contacts"]) == 4
            and all(
                bool(side.get("in_contact", False))
                for side in row["status"]["contacts"].values()
            )
            for row in samples
        ]
        odom_speeds = np.asarray(
            [
                math.hypot(row["odom_twist"][0], row["odom_twist"][1])
                for row in samples
            ]
        )
        truth_twist_speeds = np.asarray(
            [
                math.hypot(row["truth_twist"][0], row["truth_twist"][1])
                for row in samples
            ]
        )
        physx_speeds = np.asarray(
            [
                math.hypot(
                    row["physx_root_twist"][0],
                    row["physx_root_twist"][1],
                )
                if row["physx_root_twist"] is not None
                else np.nan
                for row in samples
            ]
        )
        max_wheel = max(
            (
                abs(float(value))
                for row in samples
                for value in row["wheel_velocity"].values()
            ),
            default=0.0,
        )
        result = {
            "target_m_s": target,
            "run_simulation_seconds": float(times[-1] - times[0])
            if times.size > 1
            else 0.0,
            "truth_displacement_m": (positions[-1, :2] - positions[0, :2]).tolist()
            if len(positions)
            else [0.0, 0.0],
            "truth_path_length_m": float(
                np.sum(np.linalg.norm(np.diff(positions[:, :2], axis=0), axis=1))
            )
            if len(positions) > 1
            else 0.0,
            "steady_average_speed_m_s": steady_mean,
            "steady_peak_speed_m_s": steady_peak,
            "peak_speed_m_s": float(np.max(planar_speeds))
            if planar_speeds.size
            else 0.0,
            "steady_speed_error_m_s": steady_mean - target,
            "wheel_odom_steady_average_speed_m_s": float(
                np.mean(odom_speeds[steady_mask])
            )
            if steady_mask.any()
            else None,
            "wheel_odom_minus_truth_mean_m_s": (
                float(np.mean(odom_speeds[steady_mask] - steady))
                if steady_mask.any() and steady.size == int(steady_mask.sum())
                else None
            ),
            "physx_root_peak_speed_m_s": (
                float(np.nanmax(physx_speeds))
                if np.isfinite(physx_speeds).any()
                else None
            ),
            "physx_root_steady_speed_m_s": (
                float(np.nanmean(physx_speeds[steady_mask]))
                if np.isfinite(physx_speeds[steady_mask]).any()
                else None
            ),
            "ground_truth_twist_peak_speed_m_s": (
                float(np.max(truth_twist_speeds))
                if truth_twist_speeds.size
                else None
            ),
            "acceleration_time_to_95pct_s": acceleration_time,
            "stop_start_m": stop_start.tolist(),
            "stop_end_m": stop_end.tolist(),
            "stop_distance_m": stop_distance,
            "max_abs_wheel_rate_rad_s": max_wheel,
            "max_chassis_tilt_rad": float(np.max(tilt)) if tilt.size else None,
            "four_wheel_contact_fraction": (
                sum(contacts_ok) / len(contacts_ok) if contacts_ok else 0.0
            ),
            "inside_field": bool(
                np.all(positions[:, 0] > -6.15)
                and np.all(positions[:, 0] < 6.15)
                and np.all(positions[:, 1] > -4.15)
                and np.all(positions[:, 1] < 4.15)
            )
            if len(positions)
            else False,
            "samples": samples,
            "stop_samples": stop_samples,
        }
        result["checks"] = {
            "positive_forward_direction": result["truth_displacement_m"][1] > 0.05,
            "steady_speed_within_tolerance": (
                abs(steady_mean - target) <= 0.07
            ),
            "target_0p5_in_acceptance_band": (
                target != 0.50
                or STEADY_TARGET_LOW <= steady_mean <= STEADY_TARGET_HIGH
            ),
            "four_wheel_contact": result["four_wheel_contact_fraction"] >= 0.80,
            "chassis_upright": (
                result["max_chassis_tilt_rad"] is not None
                and result["max_chassis_tilt_rad"] < math.radians(5.0)
            ),
            "wheel_rate_within_limit": max_wheel <= 10.65,
            "inside_field": result["inside_field"],
            "stopped": stop_distance < 2.0,
        }
        spike_rows = []
        for index, row in enumerate(samples):
            spike_rows.append(
                {
                    "sim_s": row["sim_s"],
                    "position_diff_speed_m_s": (
                        float(planar_speeds[index])
                        if index < len(planar_speeds)
                        else None
                    ),
                    "ground_truth_twist_speed_m_s": float(
                        truth_twist_speeds[index]
                    ),
                    "physx_root_speed_m_s": (
                        float(physx_speeds[index])
                        if np.isfinite(physx_speeds[index])
                        else None
                    ),
                    "wheel_odom_speed_m_s": float(
                        math.hypot(
                            row["odom_twist"][0], row["odom_twist"][1]
                        )
                    ),
                    "command": row["status"]["clamped_applied_twist"],
                    "wheel_targets": row["status"]["wheel_targets"],
                    "wheel_velocity": row["wheel_velocity"],
                    "steer_position": row["steer_position"],
                    "contacts": row["status"]["contacts"],
                    "orientation_wxyz": row["orientation_wxyz"],
                }
            )
        spike_dir = ROOT / "runs/speed_spike"
        spike_dir.mkdir(parents=True, exist_ok=True)
        csv_path = spike_dir / f"stage_{target:.2f}.csv"
        import csv

        with csv_path.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(
                stream, fieldnames=spike_rows[0].keys()
            )
            writer.writeheader()
            writer.writerows(spike_rows)
        result["spike_csv"] = str(csv_path)
        return result

    deadline = time.monotonic() + 45.0
    required_topics = ("joint", "odom", "truth", "status", "physx")
    while time.monotonic() < deadline and not all(
        latest[key] is not None for key in required_topics
    ):
        rclpy.spin_once(node, timeout_sec=0.05)
    if not all(latest[key] is not None for key in required_topics):
        raise RuntimeError("V014.1 control topics are not live")

    stages = []
    try:
        for speed in args.speeds:
            reset_and_play()
            stages.append(record_stage(float(speed)))
    finally:
        publish(0.0, 0.0, 0.0)
        estop_publisher.publish(Bool(data=False))

    all_checks = all(
        all(stage["checks"].values()) for stage in stages
    ) and any(
        stage["target_m_s"] == 0.50 for stage in stages
    )
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-SPEED-001",
        "status": (
            "V014_2_FOUR_SWERVE_0P5_MPS_PASS"
            if all_checks
            else "V014_2_FOUR_SWERVE_SPEED_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "scene": CONFIG["scene"],
        "scene_sha256": CONFIG["scene_sha256"],
        "configured_max_translation_m_s": 0.50,
        "configured_wheel_rate_limit_rad_s": 10.5,
        "configured_wheel_acceleration_rad_s2": 8.0,
        "wheel_radius_m": 0.0525,
        "theoretical_wheel_rate_for_0p5_rad_s": 0.5 / 0.0525,
        "message_counts": counts,
        "stages": stages,
        "all_checks_pass": all_checks,
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "status": result["status"],
                "stages": [
                    {
                        key: stage[key]
                        for key in (
                            "target_m_s",
                            "steady_average_speed_m_s",
                            "steady_peak_speed_m_s",
                            "steady_speed_error_m_s",
                            "acceleration_time_to_95pct_s",
                            "stop_distance_m",
                            "max_abs_wheel_rate_rad_s",
                            "max_chassis_tilt_rad",
                            "four_wheel_contact_fraction",
                            "checks",
                        )
                    }
                    for stage in stages
                ],
            },
            indent=2,
        )
    )
    node.destroy_node()
    rclpy.shutdown()
    return 0 if all_checks else 1


if __name__ == "__main__":
    raise SystemExit(main())
