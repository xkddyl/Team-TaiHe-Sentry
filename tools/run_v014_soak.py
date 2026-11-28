#!/usr/bin/env python3
"""Ten-minute continuous V014 control and feedback stability test."""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2
from std_msgs.msg import Bool, Float64, String
from tf2_msgs.msg import TFMessage


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/v014_soak"


def gpu_sample():
    result = subprocess.run(
        [
            "nvidia-smi",
            "--query-gpu=memory.used,memory.total,utilization.gpu",
            "--format=csv,noheader,nounits",
        ],
        text=True,
        capture_output=True,
        check=False,
    )
    return result.stdout.strip() or result.stderr.strip()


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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=600.0)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=None)
    node = rclpy.create_node(
        "v014_ten_minute_soak",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    latest = {
        "joint": None,
        "odom": None,
        "truth": None,
        "status": None,
        "counts": {
            "joint": 0,
            "odom": 0,
            "truth": 0,
            "status": 0,
            "camera": 0,
            "lidar": 0,
            "imu": 0,
            "colored": 0,
            "projection": 0,
            "tf": 0,
            "tf_static": 0,
            "clock": 0,
        },
    }
    invalid = {"nan": 0, "wrong_joint_count": 0, "wrong_joint_names": 0}
    ground = {
        "initial_xy": None,
        "min_z": math.inf,
        "max_z": -math.inf,
        "max_planar_radius": 0.0,
    }
    timing = {
        "joint_last_wall": None,
        "joint_max_gap_s": 0.0,
        "joint_max_gap_at_s": None,
        "measurement_start_wall": None,
    }
    contact_health = {
        "samples": 0,
        "all_four_contact_samples": 0,
        "sensor_error_samples": 0,
    }
    expected_joints = set(CONFIG["active_joint_names"])

    def joint_callback(message):
        latest["joint"] = message
        latest["counts"]["joint"] += 1
        now = time.monotonic()
        if timing["joint_last_wall"] is not None:
            gap = now - timing["joint_last_wall"]
            if gap > timing["joint_max_gap_s"]:
                timing["joint_max_gap_s"] = gap
                timing["joint_max_gap_at_s"] = (
                    now - timing["measurement_start_wall"]
                    if timing["measurement_start_wall"] is not None
                    else None
                )
        timing["joint_last_wall"] = now
        if len(message.name) != 10:
            invalid["wrong_joint_count"] += 1
        if set(message.name) != expected_joints:
            invalid["wrong_joint_names"] += 1
        if not all(math.isfinite(value) for value in message.position):
            invalid["nan"] += 1

    def odom_callback(message):
        latest["odom"] = message
        latest["counts"]["odom"] += 1
        values = (
            message.pose.pose.position.x,
            message.pose.pose.position.y,
            message.pose.pose.orientation.z,
            message.pose.pose.orientation.w,
            message.twist.twist.linear.x,
            message.twist.twist.linear.y,
            message.twist.twist.angular.z,
        )
        if not all(math.isfinite(value) for value in values):
            invalid["nan"] += 1

    def truth_callback(message):
        latest["truth"] = message
        latest["counts"]["truth"] += 1
        position = message.pose.pose.position
        ground["min_z"] = min(ground["min_z"], float(position.z))
        ground["max_z"] = max(ground["max_z"], float(position.z))
        if ground["initial_xy"] is None:
            ground["initial_xy"] = [float(position.x), float(position.y)]
        else:
            ground["max_planar_radius"] = max(
                ground["max_planar_radius"],
                math.hypot(
                    float(position.x) - ground["initial_xy"][0],
                    float(position.y) - ground["initial_xy"][1],
                ),
            )

    def status_callback(message):
        latest["status"] = json.loads(message.data)
        latest["counts"]["status"] += 1
        contacts = latest["status"].get("wheel_contacts", {})
        if contacts:
            contact_health["samples"] += 1
            if any("error" in value for value in contacts.values()):
                contact_health["sensor_error_samples"] += 1
            elif len(contacts) == 4 and all(
                bool(value.get("in_contact", False))
                for value in contacts.values()
            ):
                contact_health["all_four_contact_samples"] += 1

    def counter_callback(name):
        def callback(_message):
            latest["counts"][name] += 1

        return callback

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
    sensor_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=5,
    )
    reliable_sensor_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=5,
    )
    static_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=5,
    )
    for message_type, topic, name, qos in (
        (Image, CONFIG["ros2"]["image_topic"], "camera", sensor_qos),
        (CameraInfo, CONFIG["ros2"]["camera_info_topic"], "camera", sensor_qos),
        (PointCloud2, CONFIG["ros2"]["lidar_topic"], "lidar", sensor_qos),
        (Imu, CONFIG["ros2"]["imu_topic"], "imu", sensor_qos),
        (
            PointCloud2,
            CONFIG["ros2"]["colored_points_topic"],
            "colored",
            reliable_sensor_qos,
        ),
        (
            Image,
            "/sentry/fusion/lidar_projection/image",
            "projection",
            reliable_sensor_qos,
        ),
        (TFMessage, CONFIG["ros2"]["tf_topic"], "tf", reliable_sensor_qos),
        (TFMessage, CONFIG["ros2"]["tf_static_topic"], "tf_static", static_qos),
        (Clock, CONFIG["ros2"]["clock_topic"], "clock", sensor_qos),
    ):
        node.create_subscription(
            message_type,
            topic,
            counter_callback(name),
            qos,
        )
    command_publisher = node.create_publisher(
        Twist, CONFIG["control"]["command_topic"], 30
    )
    estop_publisher = node.create_publisher(
        Bool, CONFIG["control"]["emergency_stop_topic"], 30
    )
    yaw_publisher = node.create_publisher(
        Float64, CONFIG["control"]["gimbal_yaw_command_topic"], 10
    )
    pitch_publisher = node.create_publisher(
        Float64, CONFIG["control"]["gimbal_pitch_command_topic"], 10
    )

    def publish_command(vector):
        message = Twist()
        message.linear.x = float(vector[0])
        message.linear.y = float(vector[1])
        message.angular.z = float(vector[2])
        command_publisher.publish(message)

    run_gui_script("stop_v014_timeline.py")
    time.sleep(2.0)
    run_gui_script("play_v014_timeline.py")
    startup_deadline = time.monotonic() + 45.0
    while time.monotonic() < startup_deadline:
        publish_command([0.0, 0.0, 0.0])
        rclpy.spin_once(node, timeout_sec=0.05)
        if all(
            latest[key] is not None for key in ("joint", "odom", "truth", "status")
        ):
            break
    if not all(
        latest[key] is not None for key in ("joint", "odom", "truth", "status")
    ):
        raise RuntimeError("soak topics did not become live after Play")

    start_wall = time.monotonic()
    timing["measurement_start_wall"] = start_wall
    duration = max(float(args.duration), 1.0)
    command_phases = (
        ("FORWARD", [0.20, 0.0, 0.0], 10.0),
        ("STOP_A", [0.0, 0.0, 0.0], 4.0),
        ("REVERSE", [-0.20, 0.0, 0.0], 10.0),
        ("STOP_B", [0.0, 0.0, 0.0], 4.0),
    )
    cycle_s = sum(item[2] for item in command_phases)
    phase_records = []
    gpu_samples = []
    next_gpu = start_wall
    next_status = start_wall
    next_command = start_wall
    mid_estop_done = False

    while time.monotonic() - start_wall < duration:
        elapsed = time.monotonic() - start_wall
        cycle_elapsed = elapsed % cycle_s
        accumulated = 0.0
        active = command_phases[-1]
        for phase in command_phases:
            if cycle_elapsed < accumulated + phase[2]:
                active = phase
                break
            accumulated += phase[2]
        if not mid_estop_done and elapsed >= duration / 2.0:
            estop_publisher.publish(Bool(data=True))
            estop_start = time.monotonic()
            estop_observed_status = None
            while time.monotonic() - estop_start < 2.0:
                publish_command([0.04, 0.0, 0.0])
                rclpy.spin_once(node, timeout_sec=0.01)
                if (
                    latest["status"]
                    and latest["status"].get("state")
                    == "EMERGENCY_STOPPED"
                    and all(
                        abs(float(value)) < 1.0e-6
                        for value in latest["status"]
                        .get("wheel_target_rad_s", {})
                        .values()
                    )
                ):
                    estop_observed_status = dict(latest["status"])
                time.sleep(0.03)
            estop_publisher.publish(Bool(data=False))
            mid_estop_done = True
            phase_records.append(
                {
                    "name": "MIDPOINT_ESTOP",
                    "elapsed_s": elapsed,
                    "status": estop_observed_status,
                }
            )
        now = time.monotonic()
        if now >= next_command:
            publish_command(active[1])
            gimbal_phase = int(elapsed // 7.0) % 3
            yaw_command = {0: 0.0, 1: 0.5, 2: -0.5}[gimbal_phase]
            pitch_command = {0: 0.0, 1: 0.08, 2: -0.08}[gimbal_phase]
            yaw_publisher.publish(Float64(data=yaw_command))
            pitch_publisher.publish(Float64(data=pitch_command))
            next_command = now + 0.05
        rclpy.spin_once(node, timeout_sec=0.005)
        if now >= next_gpu:
            gpu_samples.append({"elapsed_s": elapsed, "gpu": gpu_sample()})
            next_gpu = now + 20.0
        if now >= next_status:
            progress = {
                "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                "elapsed_s": elapsed,
                "requested_duration_s": duration,
                "phase": active[0],
                "counts": latest["counts"],
                "invalid": invalid,
                "ground": ground,
                "control_state": (
                    latest["status"].get("state")
                    if latest["status"]
                    else None
                ),
                "gpu": gpu_samples[-1]["gpu"] if gpu_samples else None,
            }
            (OUTPUT / "PROGRESS.json").write_text(
                json.dumps(progress, indent=2) + "\n",
                encoding="utf-8",
            )
            next_status = now + 10.0
        time.sleep(0.005)

    command_publisher.publish(Twist())
    final_stop_deadline = time.monotonic() + 10.0
    while time.monotonic() < final_stop_deadline:
        rclpy.spin_once(node, timeout_sec=0.01)
        targets = (
            latest["status"].get("wheel_target_rad_s", {})
            if latest["status"]
            else {}
        )
        if targets and all(
            abs(float(value)) < 1.0e-6 for value in targets.values()
        ):
            break
        time.sleep(0.02)
    elapsed_wall = time.monotonic() - start_wall
    checks = {
        "duration_at_least_600s": elapsed_wall >= 600.0,
        "midpoint_estop_executed": mid_estop_done,
        "midpoint_estop_state_latched": (
            phase_records
            and phase_records[-1].get("status") is not None
            and phase_records[-1]["status"].get("state")
            == "EMERGENCY_STOPPED"
        ),
        "midpoint_estop_targets_zero": (
            phase_records
            and phase_records[-1].get("status") is not None
            and all(
                abs(float(value)) < 1.0e-6
                for value in phase_records[-1]["status"]
                .get("wheel_target_rad_s", {})
                .values()
            )
        ),
        "all_message_counts_positive": all(
            value > 0 for value in latest["counts"].values()
        ),
        "camera_frames_observed": latest["counts"]["camera"] > 0,
        "lidar_frames_observed": latest["counts"]["lidar"] > 0,
        "imu_frames_observed": latest["counts"]["imu"] > 0,
        "colored_clouds_observed": latest["counts"]["colored"] > 0,
        "projection_images_observed": latest["counts"]["projection"] > 0,
        "tf_streams_observed": (
            latest["counts"]["tf"] > 0
            and latest["counts"]["tf_static"] > 0
        ),
        "joint_state_rate_above_1hz": (
            latest["counts"]["joint"] / elapsed_wall >= 1.0
        ),
        "odom_rate_above_1hz": (
            latest["counts"]["odom"] / elapsed_wall >= 1.0
        ),
        "joint_feedback_gap_below_3s": timing["joint_max_gap_s"] < 3.0,
        "no_nonfinite_feedback": invalid["nan"] == 0,
        "ten_joints_on_every_sample": invalid["wrong_joint_count"] == 0,
        "stable_joint_names": invalid["wrong_joint_names"] == 0,
        "contact_sensor_error_free": contact_health["sensor_error_samples"] == 0,
        "contact_coverage_above_half": (
            contact_health["samples"] > 0
            and contact_health["all_four_contact_samples"]
            / contact_health["samples"]
            >= 0.50
        ),
        "robot_remained_on_soak_ground": (
            math.isfinite(ground["min_z"])
            and ground["min_z"] > 0.05
            and ground["max_z"] < 0.50
        ),
        "ground_height_span_below_0p35m": (
            math.isfinite(ground["min_z"])
            and ground["max_z"] - ground["min_z"] < 0.35
        ),
        "planar_excursion_below_8m": ground["max_planar_radius"] < 8.0,
        "final_wheel_targets_zero": (
            latest["status"] is not None
            and all(
                abs(float(value)) < 1.0e-6
                for value in latest["status"]
                .get("wheel_target_rad_s", {})
                .values()
            )
        ),
    }
    result = {
        "status": (
            "V014_2_10_MINUTE_SOAK_PASS"
            if all(checks.values())
            else "V014_2_10_MINUTE_SOAK_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "requested_duration_s": duration,
        "observed_wall_duration_s": elapsed_wall,
        "profile": "V014_2_FORWARD_REVERSE_0P2_MPS_WITH_GIMBAL_AND_MIDPOINT_ESTOP",
        "message_counts": latest["counts"],
        "rates_hz": {
            key: value / elapsed_wall
            for key, value in latest["counts"].items()
        },
        "sensor_rates_hz": {
            key: latest["counts"][key] / elapsed_wall
            for key in (
                "camera",
                "lidar",
                "imu",
                "colored",
                "projection",
                "tf",
                "tf_static",
                "clock",
            )
        },
        "invalid": invalid,
        "contact_health": {
            **contact_health,
            "all_four_contact_fraction": (
                contact_health["all_four_contact_samples"]
                / contact_health["samples"]
                if contact_health["samples"]
                else 0.0
            ),
        },
        "ground_stability": ground,
        "midpoint_estop": phase_records[-1] if phase_records else None,
        "last_control_status": latest["status"],
        "last_odom": {
            "position": [
                latest["odom"].pose.pose.position.x,
                latest["odom"].pose.pose.position.y,
            ],
            "frame_id": latest["odom"].header.frame_id,
        }
        if latest["odom"]
        else None,
        "gpu_samples": gpu_samples,
        "feedback_timing": timing,
        "checks": checks,
    }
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
