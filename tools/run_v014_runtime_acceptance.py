#!/usr/bin/env python3
"""Exercise the persistent V014 cmd_vel, feedback, odom and safety runtime."""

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
OUTPUT = ROOT / "runs/v014_runtime_acceptance"
FORWARD_WORLD = np.array(
    [0.0006634136894376857, 0.9999843312603384, 0.0]
)
LEFT_WORLD = np.array(
    [-0.999997429704495, 0.0006513506992087436, 0.0]
)


def json_safe(value):
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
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
        "v014_runtime_acceptance",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    latest = {
        "joint": None,
        "odom": None,
        "ground_truth": None,
        "status": None,
        "joint_messages": 0,
        "odom_messages": 0,
        "ground_truth_messages": 0,
        "status_messages": 0,
    }

    def joint_callback(message):
        latest["joint"] = message
        latest["joint_messages"] += 1

    def odom_callback(message):
        latest["odom"] = message
        latest["odom_messages"] += 1

    def truth_callback(message):
        latest["ground_truth"] = message
        latest["ground_truth_messages"] += 1

    def status_callback(message):
        try:
            latest["status"] = json.loads(message.data)
        except json.JSONDecodeError:
            latest["status"] = {"raw": message.data}
        latest["status_messages"] += 1

    node.create_subscription(
        JointState, CONFIG["ros2"]["joint_states_topic"], joint_callback, 30
    )
    node.create_subscription(
        Odometry, CONFIG["ros2"]["wheel_odom_topic"], odom_callback, 30
    )
    node.create_subscription(
        Odometry,
        CONFIG["ros2"]["ground_truth_odom_topic"],
        truth_callback,
        30,
    )
    node.create_subscription(
        String, CONFIG["ros2"]["control_status_topic"], status_callback, 30
    )
    command_publisher = node.create_publisher(
        Twist, CONFIG["control"]["command_topic"], 30
    )
    estop_publisher = node.create_publisher(
        Bool, CONFIG["control"]["emergency_stop_topic"], 30
    )

    def publish_command(vector):
        message = Twist()
        message.linear.x = float(vector[0])
        message.linear.y = float(vector[1])
        message.linear.z = 0.0
        message.angular.x = 0.0
        message.angular.y = 0.0
        message.angular.z = float(vector[2])
        command_publisher.publish(message)

    def publish_estop(value):
        estop_publisher.publish(Bool(data=bool(value)))

    def spin_for(seconds, command=None, publish_period=0.05):
        deadline = time.monotonic() + seconds
        last_publish = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if command is not None and now - last_publish >= publish_period:
                publish_command(command)
                last_publish = now
            rclpy.spin_once(node, timeout_sec=0.01)
            if latest["joint"] is not None:
                for joint_name, value in zip(
                    latest["joint"].name,
                    latest["joint"].position,
                    strict=True,
                ):
                    joint_ranges[joint_name]["min"] = min(
                        joint_ranges[joint_name]["min"], float(value)
                    )
                    joint_ranges[joint_name]["max"] = max(
                        joint_ranges[joint_name]["max"], float(value)
                    )
            if latest["status"] is not None:
                all_status_states.add(latest["status"].get("state"))

    def sim_stamp_seconds():
        message = latest["ground_truth"]
        if message is None:
            return None
        return (
            float(message.header.stamp.sec)
            + float(message.header.stamp.nanosec) * 1.0e-9
        )

    def spin_for_sim(seconds, command, publish_period=0.05):
        start_stamp = None
        last_publish = 0.0
        wall_deadline = time.monotonic() + max(30.0, seconds * 10.0)
        while time.monotonic() < wall_deadline:
            now = time.monotonic()
            if now - last_publish >= publish_period:
                publish_command(command)
                last_publish = now
            rclpy.spin_once(node, timeout_sec=0.01)
            if latest["joint"] is not None:
                for joint_name, value in zip(
                    latest["joint"].name,
                    latest["joint"].position,
                    strict=True,
                ):
                    joint_ranges[joint_name]["min"] = min(
                        joint_ranges[joint_name]["min"], float(value)
                    )
                    joint_ranges[joint_name]["max"] = max(
                        joint_ranges[joint_name]["max"], float(value)
                    )
            if latest["status"] is not None:
                all_status_states.add(latest["status"].get("state"))
            stamp = sim_stamp_seconds()
            if start_stamp is None and stamp is not None:
                start_stamp = stamp
            if start_stamp is not None and stamp - start_stamp >= seconds:
                return
        raise RuntimeError(f"simulation-time drive phase timed out after {seconds}s")

    for _ in range(300):
        if (
            latest["joint"] is not None
            and latest["odom"] is not None
            and latest["ground_truth"] is not None
            and latest["status"] is not None
        ):
            break
        rclpy.spin_once(node, timeout_sec=0.05)
    if (
        latest["joint"] is None
        or latest["odom"] is None
        or latest["ground_truth"] is None
        or latest["status"] is None
    ):
        raise RuntimeError("V014 control/feedback topics did not become live")
    discovery_deadline = time.monotonic() + 8.0
    while (
        command_publisher.get_subscription_count() <= 0
        and time.monotonic() < discovery_deadline
    ):
        rclpy.spin_once(node, timeout_sec=0.05)
    if command_publisher.get_subscription_count() <= 0:
        raise RuntimeError("V014 runtime has no /sentry/cmd_vel subscription")

    def ground_truth_pose():
        message = latest["ground_truth"]
        position = message.pose.pose.position
        return np.array([position.x, position.y, position.z], dtype=float)

    def ground_truth_yaw():
        quaternion = latest["ground_truth"].pose.pose.orientation
        return math.atan2(
            2.0
            * (
                quaternion.w * quaternion.z
                + quaternion.x * quaternion.y
            ),
            1.0
            - 2.0
            * (
                quaternion.y * quaternion.y
                + quaternion.z * quaternion.z
            ),
        )

    def odom_pose():
        message = latest["odom"]
        position = message.pose.pose.position
        quaternion = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (quaternion.w * quaternion.z),
            1.0 - 2.0 * (quaternion.z * quaternion.z),
        )
        return np.array([position.x, position.y, yaw], dtype=float)

    joint_names = list(latest["joint"].name)
    joint_ranges = {
        name: {"min": math.inf, "max": -math.inf} for name in joint_names
    }
    all_status_states = set()
    phase_records = []
    command_sequences = (
        ("FORWARD", np.array([0.04, 0.0, 0.0]), 12.0),
        ("REVERSE", np.array([-0.04, 0.0, 0.0]), 12.0),
        ("LEFT", np.array([0.0, 0.035, 0.0]), 12.0),
        ("RIGHT", np.array([0.0, -0.035, 0.0]), 12.0),
        ("ROTATE", np.array([0.0, 0.0, 0.12]), 12.0),
        ("STOP", np.zeros(3), 1.0),
    )

    for name, command, duration in command_sequences:
        start_truth = ground_truth_pose()
        start_truth_yaw = ground_truth_yaw()
        start_odom = odom_pose()
        start_wall = time.monotonic()
        start_sim_stamp = sim_stamp_seconds()
        spin_for(duration, command)
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.01)
        publish_command(np.zeros(3))
        spin_for(1.0)
        end_truth = ground_truth_pose()
        end_truth_yaw = ground_truth_yaw()
        end_odom = odom_pose()
        end_sim_stamp = sim_stamp_seconds()
        delta_world = end_truth - start_truth
        delta_control = np.array(
            [
                float(np.dot(delta_world, FORWARD_WORLD)),
                float(np.dot(delta_world, LEFT_WORLD)),
            ]
        )
        delta_odom = end_odom[:2] - start_odom[:2]
        phase_records.append(
            {
                "name": name,
                "command": command.tolist(),
                "requested_wall_duration_s": duration,
                "simulation_duration_s": (
                    end_sim_stamp - start_sim_stamp
                    if start_sim_stamp is not None
                    and end_sim_stamp is not None
                    else None
                ),
                "wall_duration_s": time.monotonic() - start_wall,
                "ground_truth_delta_control_m": delta_control.tolist(),
                "ground_truth_displacement_world_m": float(
                    np.linalg.norm(delta_world)
                ),
                "ground_truth_yaw_delta_rad": float(
                    math.atan2(
                        math.sin(end_truth_yaw - start_truth_yaw),
                        math.cos(end_truth_yaw - start_truth_yaw),
                    )
                ),
                "wheel_odom_delta_xy_m": delta_odom.tolist(),
                "wheel_odom_yaw_delta_rad": float(
                    math.atan2(
                        math.sin(end_odom[2] - start_odom[2]),
                        math.cos(end_odom[2] - start_odom[2]),
                    )
                ),
                "status": latest["status"],
            }
        )

    # A command that stops being published must trigger wheel stop.
    spin_for(0.8, command=np.array([0.04, 0.0, 0.0]))
    timeout_observed = False
    deadline = time.monotonic() + 4.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if (
            latest["status"] is not None
            and latest["status"].get("state")
            == "COMMAND_TIMEOUT_STOPPED"
        ):
            timeout_observed = True
            break
        time.sleep(0.02)
    timeout_status = dict(latest["status"])
    all_status_states.add(timeout_status.get("state"))
    timeout_zero_status = dict(latest["status"])
    zero_deadline = time.monotonic() + 4.0
    while time.monotonic() < zero_deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        targets = (
            latest["status"].get("wheel_target_rad_s", {})
            if latest["status"]
            else {}
        )
        if targets and all(
            abs(float(value)) < 1.0e-6 for value in targets.values()
        ):
            timeout_zero_status = dict(latest["status"])
            break

    # Emergency stop must override a continuously published motion command.
    publish_estop(True)
    spin_for(0.8, command=np.array([0.04, 0.0, 0.0]))
    estop_status = dict(latest["status"])
    all_status_states.add(estop_status.get("state"))
    publish_estop(False)
    spin_for(0.6, command=np.zeros(3))

    by_name = {record["name"]: record for record in phase_records}
    odom_direction = {
        "forward": by_name["FORWARD"]["wheel_odom_delta_xy_m"][0] > 0.002,
        "reverse": by_name["REVERSE"]["wheel_odom_delta_xy_m"][0] < -0.002,
        "left": by_name["LEFT"]["wheel_odom_delta_xy_m"][1] > 0.002,
        "right": by_name["RIGHT"]["wheel_odom_delta_xy_m"][1] < -0.002,
    }
    truth_direction = {
        "forward": by_name["FORWARD"]["ground_truth_delta_control_m"][0]
        > 0.01,
        "reverse": by_name["REVERSE"]["ground_truth_delta_control_m"][0]
        < -0.01,
        "left": by_name["LEFT"]["ground_truth_delta_control_m"][1] > 0.005,
        "right": by_name["RIGHT"]["ground_truth_delta_control_m"][1] < -0.005,
    }
    checks = {
        "ten_joint_names": len(joint_names) == 10
        and set(joint_names) == set(CONFIG["active_joint_names"]),
        "joint_state_rate_nonzero": latest["joint_messages"] >= 100,
        "wheel_odom_rate_nonzero": latest["odom_messages"] >= 100,
        "ground_truth_is_separate": latest["ground_truth_messages"] >= 100,
        "forward_truth_motion": truth_direction["forward"],
        "reverse_truth_motion": truth_direction["reverse"],
        "left_truth_motion": truth_direction["left"],
        "right_truth_motion": truth_direction["right"],
        "wheel_odom_forward_direction": odom_direction["forward"],
        "wheel_odom_reverse_direction": odom_direction["reverse"],
        "wheel_odom_left_direction": odom_direction["left"],
        "wheel_odom_right_direction": odom_direction["right"],
        "steer_joint_feedback_changes": all(
            joint_ranges[name]["max"] - joint_ranges[name]["min"] > 0.01
            for name in CONFIG["steer_joint_names"]
        ),
        "wheel_joint_feedback_changes": all(
            joint_ranges[name]["max"] - joint_ranges[name]["min"] > 0.05
            for name in CONFIG["wheel_joint_names"]
        ),
        "all_joint_ranges_observed": all(
            math.isfinite(value["min"]) and math.isfinite(value["max"])
            for value in joint_ranges.values()
        ),
        "all_phase_displacements_bounded": all(
            record["ground_truth_displacement_world_m"] < 1.0
            for record in phase_records
        ),
        "final_ground_height_valid": 0.05
        < ground_truth_pose()[2]
        < 0.30,
        "command_timeout_state_observed": timeout_observed,
        "command_timeout_wheel_targets_reach_zero": all(
            abs(float(value)) < 1.0e-6
            for value in timeout_zero_status.get(
                "wheel_target_rad_s", {}
            ).values()
        ),
        "emergency_stop_state_observed": (
            estop_status.get("state") == "EMERGENCY_STOPPED"
        ),
    }
    result = {
        "status": (
            "V014_RUNTIME_CONTROL_PASS"
            if all(checks.values())
            else "V014_RUNTIME_CONTROL_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "scene": CONFIG["scene"],
        "joint_names": joint_names,
        "message_counts": {
            key: latest[key]
            for key in (
                "joint_messages",
                "odom_messages",
                "ground_truth_messages",
                "status_messages",
            )
        },
        "phases": phase_records,
        "joint_ranges": joint_ranges,
        "observed_status_states": sorted(
            str(value) for value in all_status_states
        ),
        "timeout_status": timeout_status,
        "timeout_zero_status": timeout_zero_status,
        "emergency_stop_status": estop_status,
        "final_odom": odom_pose().tolist(),
        "final_ground_truth": ground_truth_pose().tolist(),
        "checks": checks,
        "scope": (
            "ROS 2 Twist commands are consumed by the persistent V014 node. "
            "Motion remains PhysX-driven; wheel odometry is integrated from "
            "actual wheel joint feedback and does not read ground-truth pose."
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
