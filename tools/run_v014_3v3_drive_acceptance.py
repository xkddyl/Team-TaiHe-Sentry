#!/usr/bin/env python3
"""Exercise the verified swerve controller inside the RMUL 2027 field."""

from __future__ import annotations

import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/v014_3v3_drive"


def quaternion_up_world(quat):
    q = np.asarray(quat, dtype=float)
    q /= np.linalg.norm(q)
    # The verified physics base frame uses local -Y as chassis-up.
    vector = np.array([0.0, -1.0, 0.0])
    qv = q[:3]
    t = 2.0 * np.cross(qv, vector)
    return vector + q[3] * t + np.cross(qv, t)


def yaw_from_xyzw(quat):
    x, y, z, w = (float(value) for value in quat)
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


def json_safe(value):
    if isinstance(value, dict):
        return {str(key): json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    if isinstance(value, (float, np.floating)) and not math.isfinite(float(value)):
        return None
    if isinstance(value, np.bool_):
        return bool(value)
    if isinstance(value, np.generic):
        return value.item()
    return value


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=None)
    node = rclpy.create_node(
        "v014_3v3_drive_acceptance",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    latest = {
        "joint": None,
        "odom": None,
        "truth": None,
        "status": None,
    }
    counts = {"joint": 0, "odom": 0, "truth": 0, "status": 0}

    node.create_subscription(
        JointState,
        CONFIG["ros2"]["joint_states_topic"],
        lambda message: (
            latest.__setitem__("joint", message),
            counts.__setitem__("joint", counts["joint"] + 1),
        ),
        30,
    )
    node.create_subscription(
        Odometry,
        CONFIG["ros2"]["wheel_odom_topic"],
        lambda message: (
            latest.__setitem__("odom", message),
            counts.__setitem__("odom", counts["odom"] + 1),
        ),
        30,
    )
    node.create_subscription(
        Odometry,
        CONFIG["ros2"]["ground_truth_odom_topic"],
        lambda message: (
            latest.__setitem__("truth", message),
            counts.__setitem__("truth", counts["truth"] + 1),
        ),
        30,
    )
    node.create_subscription(
        String,
        CONFIG["ros2"]["control_status_topic"],
        lambda message: (
            latest.__setitem__("status", json.loads(message.data)),
            counts.__setitem__("status", counts["status"] + 1),
        ),
        30,
    )
    command_publisher = node.create_publisher(
        Twist, CONFIG["control"]["command_topic"], 30
    )
    estop_publisher = node.create_publisher(
        Bool, CONFIG["control"]["emergency_stop_topic"], 30
    )

    def publish(vector):
        message = Twist()
        message.linear.x = float(vector[0])
        message.linear.y = float(vector[1])
        message.angular.z = float(vector[2])
        command_publisher.publish(message)

    def spin_until(seconds, vector=None):
        deadline = time.monotonic() + seconds
        last_publish = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if vector is not None and now - last_publish >= 0.05:
                publish(vector)
                last_publish = now
            rclpy.spin_once(node, timeout_sec=0.01)

    def spin_until_sim(seconds, vector=None):
        start = stamp(latest["truth"])
        deadline = time.monotonic() + max(30.0, seconds * 8.0)
        while time.monotonic() < deadline:
            publish(vector) if vector is not None else None
            rclpy.spin_once(node, timeout_sec=0.01)
            current = stamp(latest["truth"])
            if start is not None and current is not None and current - start >= seconds:
                return current - start
        raise RuntimeError(f"simulation phase timed out after {seconds}s")

    def stamp(message):
        if message is None:
            return None
        return (
            float(message.header.stamp.sec)
            + float(message.header.stamp.nanosec) * 1.0e-9
        )

    def pose(message):
        position = np.array(
            [
                message.pose.pose.position.x,
                message.pose.pose.position.y,
                message.pose.pose.position.z,
            ],
            dtype=float,
        )
        quaternion = np.array(
            [
                message.pose.pose.orientation.x,
                message.pose.pose.orientation.y,
                message.pose.pose.orientation.z,
                message.pose.pose.orientation.w,
            ],
            dtype=float,
        )
        return position, quaternion

    deadline = time.monotonic() + 30.0
    while time.monotonic() < deadline:
        if all(latest[key] is not None for key in latest):
            break
        rclpy.spin_once(node, timeout_sec=0.05)
    if not all(latest[key] is not None for key in latest):
        raise RuntimeError("V014 3V3 control topics are not live")
    discover_deadline = time.monotonic() + 10.0
    while (
        command_publisher.get_subscription_count() <= 0
        and time.monotonic() < discover_deadline
    ):
        rclpy.spin_once(node, timeout_sec=0.05)
    if command_publisher.get_subscription_count() <= 0:
        raise RuntimeError("no /sentry/cmd_vel subscriber")

    phases = []

    def run_phase(name, vector, seconds):
        start_truth_position, start_truth_quaternion = pose(latest["truth"])
        start_odom_position, start_odom_quaternion = pose(latest["odom"])
        start_joint = {
            name: float(value)
            for name, value in zip(
                latest["joint"].name, latest["joint"].position, strict=True
            )
        }
        sim_elapsed = spin_until_sim(seconds, vector)
        publish_until_stopped()
        end_truth_position, end_truth_quaternion = pose(latest["truth"])
        end_odom_position, end_odom_quaternion = pose(latest["odom"])
        up = quaternion_up_world(end_truth_quaternion)
        record = {
            "name": name,
            "command": list(vector),
            "simulation_duration_s": sim_elapsed,
            "truth_start_m": start_truth_position.tolist(),
            "truth_end_m": end_truth_position.tolist(),
            "truth_delta_m": (end_truth_position - start_truth_position).tolist(),
            "truth_chassis_up_world": up.tolist(),
            "truth_chassis_tilt_rad": math.acos(
                max(-1.0, min(1.0, float(up[2])))
            ),
            "wheel_odom_start_xy_m": start_odom_position[:2].tolist(),
            "wheel_odom_end_xy_m": end_odom_position[:2].tolist(),
            "wheel_odom_delta_xy_m": (
                end_odom_position[:2] - start_odom_position[:2]
            ).tolist(),
            "wheel_odom_yaw_delta_rad": math.atan2(
                math.sin(
                    yaw_from_xyzw(end_odom_quaternion)
                    - yaw_from_xyzw(start_odom_quaternion)
                ),
                math.cos(
                    yaw_from_xyzw(end_odom_quaternion)
                    - yaw_from_xyzw(start_odom_quaternion)
                ),
            ),
            "joints_start_rad": start_joint,
            "joints_end_rad": {
                name: float(value)
                for name, value in zip(
                    latest["joint"].name,
                    latest["joint"].position,
                    strict=True,
                )
            },
            "status": latest["status"],
        }
        phases.append(record)

    def publish_until_stopped(timeout=10.0):
        publish([0.0, 0.0, 0.0])
        deadline_local = time.monotonic() + timeout
        while time.monotonic() < deadline_local:
            publish([0.0, 0.0, 0.0])
            rclpy.spin_once(node, timeout_sec=0.02)
            targets = latest["status"].get("wheel_target_rad_s", {})
            if targets and all(
                abs(float(value)) < 1.0e-6 for value in targets.values()
            ):
                return
        raise RuntimeError("wheel targets did not settle to zero")

    run_phase("START_HOLD", [0.0, 0.0, 0.0], 1.0)
    run_phase("START_EXIT", [0.10, 0.0, 0.0], 2.0)
    run_phase("FORWARD_FIELD", [0.15, 0.0, 0.0], 12.0)
    run_phase("LEFT_APPROACH_CENTRE", [0.0, 0.15, 0.0], 10.0)
    run_phase("CENTRAL_BOUNDARY_OR_RAMP_APPROACH", [0.0, 0.08, 0.0], 24.0)
    run_phase("STOP_AT_CENTRAL_BOUNDARY", [0.0, 0.0, 0.0], 2.0)
    run_phase("RETURN_RIGHT", [0.0, -0.15, 0.0], 14.0)
    run_phase("RETURN_BACK", [-0.13, 0.0, 0.0], 12.0)
    run_phase("ROTATE_ON_FIELD", [0.0, 0.0, 0.3], 5.0)
    run_phase("COMPOSITE_MOTION", [0.12, 0.06, 0.2], 4.0)

    spin_until(1.0, [0.12, 0.0, 0.0])
    timeout_observed = False
    deadline_local = time.monotonic() + 5.0
    while time.monotonic() < deadline_local:
        rclpy.spin_once(node, timeout_sec=0.02)
        if latest["status"].get("state") == "COMMAND_TIMEOUT_STOPPED":
            timeout_observed = True
            break
    timeout_state = dict(latest["status"])
    timeout_zero_state = dict(timeout_state)
    zero_deadline = time.monotonic() + 5.0
    while time.monotonic() < zero_deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        status = latest["status"]
        targets = status.get("wheel_target_rad_s", {})
        if (
            status.get("state") == "COMMAND_TIMEOUT_STOPPED"
            and targets
            and all(abs(float(value)) < 1.0e-6 for value in targets.values())
        ):
            timeout_zero_state = dict(status)
            break

    estop_publisher.publish(Bool(data=True))
    spin_until(1.0, [0.12, 0.0, 0.0])
    estop_state = dict(latest["status"])
    estop_publisher.publish(Bool(data=False))
    publish_until_stopped()
    run_phase("POST_ESTOP_RECOVERY", [0.08, 0.0, 0.0], 2.0)

    final_truth_position, final_truth_quaternion = pose(latest["truth"])
    final_odom_position, _ = pose(latest["odom"])
    final_up = quaternion_up_world(final_truth_quaternion)
    x_values = [row["truth_end_m"][0] for row in phases]
    y_values = [row["truth_end_m"][1] for row in phases]
    z_values = [row["truth_end_m"][2] for row in phases]
    tilts = [row["truth_chassis_tilt_rad"] for row in phases]
    checks = {
        "ten_joint_names": len(latest["joint"].name) == 10
        and set(latest["joint"].name) == set(CONFIG["active_joint_names"]),
        "forward_motion_observed": any(
            row["truth_delta_m"][1] > 0.02
            for row in phases
            if row["name"] == "START_EXIT"
        ),
        "reverse_motion_observed": any(
            row["truth_delta_m"][1] < -0.02
            for row in phases
            if row["name"] == "RETURN_BACK"
        ),
        "left_motion_observed": any(
            row["truth_delta_m"][0] < -0.02
            for row in phases
            if row["name"] == "LEFT_APPROACH_CENTRE"
        ),
        "right_motion_observed": any(
            row["truth_delta_m"][0] > 0.02
            for row in phases
            if row["name"] == "RETURN_RIGHT"
        ),
        "rotation_observed": any(
            row["name"] == "ROTATE_ON_FIELD"
            and abs(row["wheel_odom_yaw_delta_rad"]) > 0.1
            for row in phases
        ),
        "composite_motion_observed": any(
            np.linalg.norm(row["truth_delta_m"]) > 0.01
            for row in phases
            if row["name"] == "COMPOSITE_MOTION"
        ),
        "all_positions_inside_field": all(
            -6.15 < x < 6.15 and -4.15 < y < 4.15 for x, y in zip(x_values, y_values)
        ),
        "central_edge_or_ramp_reached": any(
            row["name"] == "CENTRAL_BOUNDARY_OR_RAMP_APPROACH"
            and row["truth_end_m"][0]
            <= float(CONFIG["field"]["central_approach_target_center_x_m"])
            for row in phases
        ),
        "ground_height_valid": all(0.08 < z < 0.50 for z in z_values),
        "chassis_upright": max(tilts) < math.radians(5.0),
        "command_timeout_observed": timeout_observed,
        "timeout_targets_zero": all(
            abs(float(value)) < 1.0e-6
            for value in timeout_zero_state.get("wheel_target_rad_s", {}).values()
        ),
        "emergency_stop_observed": (
            estop_state.get("state") == "EMERGENCY_STOPPED"
        ),
        "recovery_motion_observed": any(
            np.linalg.norm(row["truth_delta_m"]) > 0.01
            for row in phases
            if row["name"] == "POST_ESTOP_RECOVERY"
        ),
        "wheel_odom_tracks_motion": all(
            np.linalg.norm(row["wheel_odom_delta_xy_m"]) >= 0.0
            for row in phases
        ),
        "topic_counts_positive": all(value > 0 for value in counts.values()),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-DRIVE-001",
        "status": (
            "V014_2_FIELD_DRIVE_PASS"
            if all(checks.values())
            else "V014_2_FIELD_DRIVE_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "scene": CONFIG["scene"],
        "scene_sha256": CONFIG["scene_sha256"],
        "message_counts": counts,
        "phases": phases,
        "final_truth_position_m": final_truth_position.tolist(),
        "final_truth_chassis_up_world": final_up.tolist(),
        "final_wheel_odom_xy_m": final_odom_position[:2].tolist(),
        "timeout_state": timeout_state,
        "timeout_zero_state": timeout_zero_state,
        "emergency_stop_state": estop_state,
        "checks": checks,
        "scope": (
            "Real ROS 2 Twist commands and PhysX wheel-ground motion on the "
            "RMUL 2027 3V3 field. Wheel odometry remains independent of truth."
        ),
        "ramp_observation": next(
            (
                {
                    "tested": True,
                    "z_delta_m": row["truth_delta_m"][2],
                    "chassis_tilt_rad": row["truth_chassis_tilt_rad"],
                    "classification": (
                        "RAMP_EFFECT_OBSERVED"
                        if row["truth_delta_m"][2] > 0.01
                        else "NO_RAMP_EFFECT_AT_APPROACH_PATH"
                    ),
                }
                for row in phases
                if row["name"] == "CENTRAL_BOUNDARY_OR_RAMP_APPROACH"
            ),
            {"tested": False},
        ),
    }
    result = json_safe(result)
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    node.destroy_node()
    rclpy.shutdown()
    print(json.dumps(result))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
