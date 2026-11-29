#!/usr/bin/env python3
"""Focused V015.4 command-timeout and safety-stop validation."""

from __future__ import annotations

import csv
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from run_provenance import begin_run, finish_run


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/timeout_stop"
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
WHEEL_NAMES = (
    "wheel_fl_joint",
    "wheel_fr_joint",
    "wheel_rl_joint",
    "wheel_rr_joint",
)


def stamp(message) -> float:
    return float(message.header.stamp.sec) + float(
        message.header.stamp.nanosec
    ) * 1e-9


def wheel_map(names, values):
    return {
        name.removeprefix("wheel_").removesuffix("_joint"): float(
            values[names.index(name)]
        )
        for name in WHEEL_NAMES
        if name in names
    }


def main() -> int:
    OUTPUT.mkdir(parents=True, exist_ok=True)
    run_directory = begin_run(
        OUTPUT,
        "timeout_stop",
        [
            ROOT / "tools/v014_motion_runtime.py",
            ROOT / "tools/run_v015_4_timeout_stop.py",
            ROOT / "config/S_ROS_FUSION_01_V014_2.json",
        ],
        CONFIG["control"],
    )
    rclpy.init()
    node = rclpy.create_node(
        "v015_4_timeout_stop",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    latest = {
        "truth": None,
        "joint": None,
        "status": None,
        "physx": None,
    }
    history = []

    def update(key, message):
        latest[key] = message
        if key == "status":
            try:
                payload = json.loads(message.data)
            except (TypeError, json.JSONDecodeError):
                return
            history.append(payload)

    node.create_subscription(
        Odometry,
        CONFIG["ros2"]["ground_truth_odom_topic"],
        lambda message: update("truth", message),
        30,
    )
    node.create_subscription(
        JointState,
        CONFIG["ros2"]["joint_states_topic"],
        lambda message: update("joint", message),
        30,
    )
    node.create_subscription(
        String,
        CONFIG["ros2"]["control_status_topic"],
        lambda message: update("status", message),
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

    def spin_for_sim(seconds, command=None):
        start = stamp(latest["truth"])
        wall_deadline = time.monotonic() + max(30.0, seconds * 20.0)
        while time.monotonic() < wall_deadline:
            if command is not None:
                publish(*command)
            rclpy.spin_once(node, timeout_sec=0.02)
            if stamp(latest["truth"]) - start >= seconds:
                return
        raise RuntimeError(f"simulation phase timed out after {seconds:g}s")

    deadline = time.monotonic() + 40.0
    while time.monotonic() < deadline and any(
        latest[key] is None for key in latest
    ):
        publish()
        rclpy.spin_once(node, timeout_sec=0.05)
    if any(latest[key] is None for key in latest):
        missing = [key for key, value in latest.items() if value is None]
        raise RuntimeError(f"control topics missing: {missing}")

    normal_start = stamp(latest["truth"])
    normal_transition = None
    spin_for_sim(0.35, (0.30, 0.0, 0.0))
    zero_sent_sim = None
    wall_deadline = time.monotonic() + 90.0
    while time.monotonic() < wall_deadline:
        if zero_sent_sim is None:
            publish()
            zero_sent_sim = stamp(latest["truth"])
        else:
            rclpy.spin_once(node, timeout_sec=0.02)
        status = json.loads(latest["status"].data)
        if status.get("state") == "COMMANDED_STOP":
            normal_transition = status
            if stamp(latest["truth"]) - zero_sent_sim >= 0.4:
                break
    if normal_transition is None:
        raise RuntimeError("normal zero command did not enter COMMANDED_STOP")

    spin_for_sim(0.35, (0.30, 0.0, 0.0))
    last_publish_sim = stamp(latest["truth"])
    last_publish_wall = time.monotonic()
    timeout_transition = None
    timeout_first_sim = None
    timeout_detected_wall = None
    wall_deadline = time.monotonic() + 120.0
    while time.monotonic() < wall_deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        status = json.loads(latest["status"].data)
        if status.get("state") == "COMMAND_TIMEOUT_STOPPED":
            timeout_transition = status
            timeout_first_sim = stamp(latest["truth"])
            timeout_detected_wall = time.monotonic()
            break
    if timeout_transition is None:
        raise RuntimeError(
            "COMMAND_TIMEOUT_STOPPED not observed within 120 wall seconds; "
            f"simulation advanced {stamp(latest['truth']) - last_publish_sim:.3f}s"
        )

    samples = []
    while stamp(latest["truth"]) - timeout_first_sim < 1.2:
        rclpy.spin_once(node, timeout_sec=0.02)
        status = json.loads(latest["status"].data)
        joint = latest["joint"]
        truth = latest["truth"]
        physx = latest["physx"]
        samples.append(
            {
                "sim_s": stamp(truth),
                "state": status.get("state"),
                "wheel_targets": status.get("wheel_target_rad_s", {}),
                "wheel_actual": wheel_map(joint.name, joint.velocity),
                "physx_planar_speed_m_s": math.hypot(
                    physx.twist.linear.x, physx.twist.linear.y
                )
                if physx
                else None,
                "truth_pose": [
                    truth.pose.pose.position.x,
                    truth.pose.pose.position.y,
                ],
            }
        )
    # The controller applies bounded wheel deceleration, so the first timeout
    # status can still contain a nonzero target. The safety gate is the
    # post-transition target, after the bounded stop has settled.
    final_targets = samples[-1]["wheel_targets"]
    final_physx_speed = samples[-1]["physx_planar_speed_m_s"]
    final_truth_speed = math.hypot(
        latest["truth"].twist.twist.linear.x,
        latest["truth"].twist.twist.linear.y,
    )

    estop_transition = None
    spin_for_sim(0.35, (0.30, 0.0, 0.0))
    estop_publisher.publish(Bool(data=True))
    wall_deadline = time.monotonic() + 30.0
    while time.monotonic() < wall_deadline:
        publish(0.30, 0.0, 0.0)
        rclpy.spin_once(node, timeout_sec=0.02)
        status = json.loads(latest["status"].data)
        if status.get("state") == "EMERGENCY_STOPPED":
            estop_transition = status
            break
    estop_publisher.publish(Bool(data=False))
    publish()

    samples_path = run_directory / "TRANSITION_SAMPLES.csv"
    with samples_path.open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=(
                "sim_s",
                "state",
                "wheel_targets",
                "wheel_actual",
                "physx_planar_speed_m_s",
                "truth_pose",
            ),
            lineterminator="\n",
        )
        writer.writeheader()
        for row in samples:
            writer.writerow(
                {
                    key: json.dumps(value) if isinstance(value, (dict, list))
                    else value
                    for key, value in row.items()
                }
            )

    checks = {
        "normal_zero_stop": normal_transition is not None,
        "timeout_state_reached": timeout_transition is not None,
        "timeout_targets_zero": bool(final_targets)
        and all(abs(float(value)) < 1e-6 for value in final_targets.values()),
        "actual_motion_stopped": (
            final_physx_speed is not None
            and final_physx_speed < 0.05
            and final_truth_speed < 0.05
        ),
        "emergency_stop": estop_transition is not None
        and all(
            abs(float(value)) < 1e-6
            for value in estop_transition.get(
                "wheel_target_rad_s", {}
            ).values()
        ),
    }
    result = {
        "schema": "TAIHE-SENTRY-V0154-TIMEOUT-STOP-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_4_TIMEOUT_STOP_PASS"
            if all(checks.values())
            else "V015_4_TIMEOUT_STOP_FAIL"
        ),
        "checks": checks,
        "timing": {
            "configured_timeout_s": CONFIG["control"]["command_timeout_s"],
            "last_publish_sim_s": last_publish_sim,
            "timeout_state_sim_s": timeout_first_sim,
            "observed_transition_sim_s": (
                timeout_first_sim - last_publish_sim
                if timeout_first_sim is not None
                else None
            ),
            "wall_detection_s": (
                timeout_detected_wall - last_publish_wall
                if timeout_detected_wall is not None
                else None
            ),
            "normal_start_sim_s": normal_start,
            "zero_command_sim_s": zero_sent_sim,
        },
        "timeout_status": timeout_transition,
        "normal_stop_status": normal_transition,
        "emergency_stop_status": estop_transition,
        "final_wheel_targets": final_targets,
        "final_physx_planar_speed_m_s": final_physx_speed,
        "final_ground_truth_planar_speed_m_s": final_truth_speed,
        "samples_csv": str(samples_path),
    }
    finish_run(
        run_directory,
        result,
        result["status"],
        failure_reason=None if all(checks.values()) else "STOP_OR_SWERVE_GATE_FAILED",
    )
    print(json.dumps(result, indent=2, allow_nan=False))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
