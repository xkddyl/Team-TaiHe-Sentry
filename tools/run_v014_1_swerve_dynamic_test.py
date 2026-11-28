#!/usr/bin/env python3
"""Exercise V014.1 lateral, rotation, composite and safety behavior."""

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
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v014_1_dynamic"
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)


def stamp(message) -> float:
    return (
        float(message.header.stamp.sec)
        + float(message.header.stamp.nanosec) * 1.0e-9
    )


def yaw(message) -> float:
    q = message.pose.pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def position(message) -> np.ndarray:
    return np.array(
        [
            message.pose.pose.position.x,
            message.pose.pose.position.y,
            message.pose.pose.position.z,
        ],
        dtype=float,
    )


def quaternion_up(message) -> np.ndarray:
    q = message.pose.pose.orientation
    value = np.array([q.x, q.y, q.z, q.w], dtype=float)
    value /= np.linalg.norm(value)
    local_up = np.array([0.0, -1.0, 0.0])
    qv = value[:3]
    t = 2.0 * np.cross(qv, local_up)
    return local_up + value[3] * t + np.cross(qv, t)


def run_gui_script(name: str) -> None:
    completed = subprocess.run(
        [
            sys.executable,
            str(ROOT / "tools/gui_link.py"),
            "run-file",
            "--file",
            str(ROOT / "tools" / name),
            "--allow-remote-exec",
        ],
        cwd=ROOT,
        text=True,
        capture_output=True,
        timeout=60.0,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"{name} failed:\n{completed.stdout}\n{completed.stderr}"
        )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-seconds", type=float, default=2.0)
    parser.add_argument("--align-timeout", type=float, default=15.0)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node(
        "v014_1_swerve_dynamic_test",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    latest = {"truth": None, "odom": None, "joint": None, "status": None}
    counts = {key: 0 for key in latest}

    def update(key, message):
        latest[key] = message
        counts[key] += 1

    node.create_subscription(
        Odometry,
        CONFIG["ros2"]["ground_truth_odom_topic"],
        lambda message: update("truth", message),
        30,
    )
    node.create_subscription(
        Odometry,
        CONFIG["ros2"]["wheel_odom_topic"],
        lambda message: update("odom", message),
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
        lambda message: update("status", json.loads(message.data)),
        30,
    )
    command_publisher = node.create_publisher(
        Twist, CONFIG["control"]["command_topic"], 30
    )
    estop_publisher = node.create_publisher(
        Bool, CONFIG["control"]["emergency_stop_topic"], 30
    )

    def publish(command=(0.0, 0.0, 0.0)):
        message = Twist()
        message.linear.x = float(command[0])
        message.linear.y = float(command[1])
        message.angular.z = float(command[2])
        command_publisher.publish(message)

    def spin_for(seconds, command=(0.0, 0.0, 0.0)):
        start = stamp(latest["truth"]) if latest["truth"] else None
        deadline = time.monotonic() + max(30.0, seconds * 8.0)
        while time.monotonic() < deadline:
            publish(command)
            rclpy.spin_once(node, timeout_sec=0.02)
            if start is not None and stamp(latest["truth"]) - start >= seconds:
                return
        raise RuntimeError("dynamic phase simulation timeout")

    def reset_play():
        old = stamp(latest["truth"]) if latest["truth"] else -1.0
        publish()
        spin_for(0.25)
        run_gui_script("stop_v014_timeline.py")
        time.sleep(2.0)
        run_gui_script("play_v014_timeline.py")
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            publish()
            rclpy.spin_once(node, timeout_sec=0.02)
            if (
                latest["truth"] is not None
                and (
                    stamp(latest["truth"]) < old - 0.25
                    or (old < 1.0 and stamp(latest["truth"]) > 0.25)
                )
                and latest["status"] is not None
            ):
                break
        spin_for(0.5)

    def run_phase(name, command, seconds=None):
        seconds = args.run_seconds if seconds is None else seconds
        align_start_stamp = stamp(latest["truth"])
        contact_samples = []
        tilt_samples = []
        alignment_time = None
        start_position = None
        start_yaw = None
        start_stamp = None
        deadline = time.monotonic() + max(90.0, (seconds + args.align_timeout) * 10.0)
        while time.monotonic() < deadline:
            publish(command)
            rclpy.spin_once(node, timeout_sec=0.02)
            if latest["status"] is not None:
                contacts_now = latest["status"].get("wheel_contacts", {})
                if len(contacts_now) == 4:
                    contact_samples.append(
                        all(
                            bool(value.get("in_contact", False))
                            for value in contacts_now.values()
                        )
                    )
            if latest["truth"] is not None:
                tilt_samples.append(
                    math.acos(
                        max(
                            -1.0,
                            min(
                                1.0,
                                float(quaternion_up(latest["truth"])[2]),
                            ),
                        )
                    )
                )
            aligned = bool(latest["status"].get("alignment_ready", False))
            sim_elapsed = stamp(latest["truth"]) - align_start_stamp
            if start_stamp is None and aligned:
                start_position = position(latest["truth"])
                start_yaw = yaw(latest["truth"])
                start_stamp = stamp(latest["truth"])
                alignment_time = sim_elapsed
            if start_stamp is not None and stamp(latest["truth"]) - start_stamp >= seconds:
                break
            if start_stamp is None and sim_elapsed >= args.align_timeout:
                raise RuntimeError(f"{name} steering did not align")
        else:
            raise RuntimeError("dynamic phase simulation timeout")
        publish()
        spin_for(0.3)
        end_position = position(latest["truth"])
        end_yaw = yaw(latest["truth"])
        contacts = latest["status"].get("wheel_contacts", {})
        return {
            "name": name,
            "command": list(command),
            "alignment_time_s": alignment_time,
            "measurement_duration_s": seconds,
            "truth_delta_m": (end_position - start_position).tolist(),
            "planar_distance_m": float(
                np.linalg.norm((end_position - start_position)[:2])
            ),
            "yaw_delta_rad": math.atan2(
                math.sin(end_yaw - start_yaw),
                math.cos(end_yaw - start_yaw),
            ),
            "chassis_tilt_rad": math.acos(
                max(-1.0, min(1.0, float(quaternion_up(latest["truth"])[2])))
            ),
            "wheel_contacts": contacts,
            "four_wheel_contact": (
                len(contacts) == 4
                and all(
                    bool(value.get("in_contact", False))
                    for value in contacts.values()
                )
            ),
            "four_wheel_contact_fraction": (
                sum(contact_samples) / len(contact_samples)
                if contact_samples
                else 0.0
            ),
            "max_chassis_tilt_rad": max(tilt_samples) if tilt_samples else 0.0,
            "status": latest["status"],
            "start_state": "RUNNING",
        }

    deadline = time.monotonic() + 40.0
    while time.monotonic() < deadline and not all(
        latest[key] is not None for key in latest
    ):
        publish()
        rclpy.spin_once(node, timeout_sec=0.05)
    if not all(latest[key] is not None for key in latest):
        raise RuntimeError("dynamic test topics are not live")

    phases = []
    reset_play()
    phases.append(run_phase("LOW_LATERAL", (0.0, 0.20, 0.0)))
    reset_play()
    phases.append(run_phase("SAFE_LATERAL", (0.0, 0.30, 0.0), 1.5))
    reset_play()
    phases.append(run_phase("ROTATE_0P5", (0.0, 0.0, 0.50), 1.5))
    reset_play()
    phases.append(run_phase("COMPOSITE", (0.25, 0.10, 0.15)))

    # Timeout stop.
    reset_play()
    spin_for(0.4, (0.30, 0.0, 0.0))
    timeout_start = time.monotonic() + 15.0
    timeout_status = None
    while time.monotonic() < timeout_start:
        rclpy.spin_once(node, timeout_sec=0.02)
        if latest["status"].get("state") == "COMMAND_TIMEOUT_STOPPED":
            targets = latest["status"].get("wheel_target_rad_s", {})
            if targets and all(abs(float(value)) < 1.0e-6 for value in targets.values()):
                timeout_status = dict(latest["status"])
                break

    # Emergency stop.
    reset_play()
    spin_for(0.5, (0.30, 0.0, 0.0))
    estop_publisher.publish(Bool(data=True))
    spin_for(0.4, (0.30, 0.0, 0.0))
    estop_status = dict(latest["status"])
    estop_publisher.publish(Bool(data=False))
    publish()

    checks = {
        "low_lateral_motion": phases[0]["planar_distance_m"] > 0.15,
        "safe_lateral_motion": phases[1]["planar_distance_m"] > 0.15,
        "rotation_motion": abs(phases[2]["yaw_delta_rad"]) > 0.30,
        "composite_translation": phases[3]["planar_distance_m"] > 0.20,
        "composite_rotation": abs(phases[3]["yaw_delta_rad"]) > 0.10,
        "four_wheel_contact": all(
            row["four_wheel_contact_fraction"] >= 0.80 for row in phases
        ),
        "chassis_upright": all(
            row["max_chassis_tilt_rad"] < math.radians(5.0) for row in phases
        ),
        "timeout_stop": timeout_status is not None,
        "emergency_stop": estop_status.get("state") == "EMERGENCY_STOPPED"
        and all(
            abs(float(value)) < 1.0e-6
            for value in estop_status.get("wheel_target_rad_s", {}).values()
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-SWERVE-DYNAMIC-001",
        "status": (
            "V014_2_SWERVE_DYNAMIC_PASS"
            if all(checks.values())
            else "V014_2_SWERVE_DYNAMIC_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "scene": CONFIG["scene"],
        "scene_sha256": CONFIG["scene_sha256"],
        "message_counts": counts,
        "phases": phases,
        "timeout_status": timeout_status,
        "emergency_stop_status": estop_status,
        "checks": checks,
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps({"status": result["status"], "checks": checks, "phases": phases}, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
