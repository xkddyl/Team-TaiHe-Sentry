#!/usr/bin/env python3
"""Run and record a complete safe RMUL 2027 3V3 field route."""

from __future__ import annotations

import json
import math
import subprocess
import sys
import time
from bisect import bisect_left
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image, Imu, JointState, PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v015_route"
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
MODE_PATH = ROOT / "runtime/mode.json"


def runtime_mode():
    if not MODE_PATH.is_file():
        return {"mode": "unknown", "camera_render": True}
    return json.loads(MODE_PATH.read_text(encoding="utf-8"))


def stamp(message):
    return float(message.header.stamp.sec) + float(
        message.header.stamp.nanosec
    ) * 1.0e-9


def json_safe(value):
    if isinstance(value, dict):
        return {str(key): json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    if isinstance(value, (float, np.floating)):
        return float(value) if math.isfinite(float(value)) else None
    if isinstance(value, (bool, np.bool_)):
        return bool(value)
    if isinstance(value, np.generic):
        return value.item()
    return value


def pose(message):
    position = message.pose.pose.position
    orientation = message.pose.pose.orientation
    return (
        np.array([position.x, position.y, position.z], dtype=float),
        np.array([orientation.x, orientation.y, orientation.z, orientation.w]),
    )


def yaw(quaternion):
    x, y, z, w = (float(value) for value in quaternion)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def chassis_up(quaternion):
    q = np.asarray(quaternion, dtype=float)
    q /= np.linalg.norm(q)
    local_up = np.array([0.0, -1.0, 0.0])
    qv = q[:3]
    t = 2.0 * np.cross(qv, local_up)
    return local_up + q[3] * t + np.cross(qv, t)


def wheel_contact_observed(status):
    contacts = status.get("wheel_contacts", {})
    return len(contacts) == 4 and all(
        bool(side.get("in_contact", False))
        or int(side.get("number_of_contacts", 0)) > 0
        for side in contacts.values()
    )


class RouteNode(Node):
    def __init__(self):
        super().__init__(
            "v014_2_route_acceptance",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.runtime_mode = runtime_mode()
        self.camera_required = bool(self.runtime_mode.get("camera_render", True))
        self.required_topics = (
            "joint",
            "odom",
            "truth",
            "status",
            "slam_odom",
            "imu",
            "lidar",
        ) + (("image",) if self.camera_required else ())
        reliable = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=30,
        )
        sensor = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.latest = {
            "joint": None,
            "odom": None,
            "truth": None,
            "status": None,
            "slam_odom": None,
            "imu": None,
            "image": None,
            "lidar": None,
        }
        self.counts = {key: 0 for key in self.latest}
        self.slam_history = []
        for name, message_type, topic, qos in (
            ("joint", JointState, "/sentry/joint_states", reliable),
            ("odom", Odometry, "/sentry/odom", reliable),
            ("truth", Odometry, "/sentry/ground_truth/odom", reliable),
            ("status", String, "/sentry/control_status", reliable),
            ("slam_odom", Odometry, "/sentry/slam/odom", reliable),
            ("imu", Imu, "/sentry/imu", sensor),
            ("image", Image, "/sentry/camera/image_raw", sensor),
            ("lidar", PointCloud2, "/sentry/lidar/points", sensor),
        ):
            self.create_subscription(
                message_type,
                topic,
                lambda message, key=name: self.update(key, message),
                qos,
            )
        self.command_publisher = self.create_publisher(Twist, "/sentry/cmd_vel", 30)
        self.estop_publisher = self.create_publisher(
            Bool, "/sentry/emergency_stop", reliable
        )
        self.reset_client = self.create_client(Trigger, "/sentry/slam/reset")

    def update(self, key, message):
        if key == "status":
            message = json.loads(message.data)
        if key == "slam_odom":
            position, quaternion = pose(message)
            self.slam_history.append(
                {
                    "stamp_s": stamp(message),
                    "position": position,
                    "quaternion": quaternion,
                }
            )
            self.slam_history = self.slam_history[-1024:]
        self.latest[key] = message
        self.counts[key] += 1

    def slam_pose_at(self, stamp_s):
        """Interpolate the estimated trajectory at a real sensor timestamp."""
        if not self.slam_history:
            position, quaternion = pose(self.latest["slam_odom"])
            return position, quaternion, stamp(self.latest["slam_odom"]), "LATEST_ONLY"
        previous = None
        following = None
        for row in self.slam_history:
            if row["stamp_s"] <= stamp_s:
                previous = row
            if row["stamp_s"] >= stamp_s:
                following = row
                break
        if previous is not None and following is not None:
            span = following["stamp_s"] - previous["stamp_s"]
            if 0.0 < span <= 0.25:
                alpha = (stamp_s - previous["stamp_s"]) / span
                position = (
                    (1.0 - alpha) * previous["position"]
                    + alpha * following["position"]
                )
                left = np.asarray(previous["quaternion"], dtype=float)
                right = np.asarray(following["quaternion"], dtype=float)
                left /= np.linalg.norm(left)
                right /= np.linalg.norm(right)
                dot = float(np.dot(left, right))
                if dot < 0.0:
                    right = -right
                    dot = -dot
                dot = min(1.0, max(-1.0, dot))
                if dot > 0.9995:
                    quaternion = (1.0 - alpha) * left + alpha * right
                    quaternion /= np.linalg.norm(quaternion)
                else:
                    theta = math.acos(dot)
                    quaternion = (
                        math.sin((1.0 - alpha) * theta) / math.sin(theta) * left
                        + math.sin(alpha * theta) / math.sin(theta) * right
                    )
                return (
                    np.asarray(position, dtype=float),
                    np.asarray(quaternion, dtype=float),
                    stamp_s,
                    "INTERPOLATED",
                )
        nearest = min(
            self.slam_history,
            key=lambda row: abs(row["stamp_s"] - stamp_s),
        )
        method = (
            "NEAREST"
            if abs(nearest["stamp_s"] - stamp_s) <= 0.25
            else "REJECTED_TIME_GAP"
        )
        return (
            nearest["position"],
            nearest["quaternion"],
            nearest["stamp_s"],
            method,
        )

    def publish(self, command):
        message = Twist()
        message.linear.x = float(command[0])
        message.linear.y = float(command[1])
        message.angular.z = float(command[2])
        self.command_publisher.publish(message)

    def spin_for(self, seconds, command=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if command is not None:
                self.publish(command)
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_topics(self, timeout=30.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.publish((0.0, 0.0, 0.0))
            rclpy.spin_once(self, timeout_sec=0.05)
            if all(self.latest[key] is not None for key in self.required_topics):
                return
        missing = [
            key for key in self.required_topics if self.latest[key] is None
        ]
        raise RuntimeError(f"missing route topics: {missing}")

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
        self.slam_history.clear()

    def wait_sim_phase(
        self,
        duration,
        command,
        sample_callback=None,
        watchdog_callback=None,
    ):
        initial_stamp = stamp(self.latest["truth"])
        start = None
        wall_deadline = time.monotonic() + max(90.0, duration * 45.0 + 20.0)
        samples = []
        last_stamp = -math.inf
        last_new_sample_wall = time.monotonic()
        while time.monotonic() < wall_deadline:
            self.publish(command)
            rclpy.spin_once(self, timeout_sec=0.02)
            current = stamp(self.latest["truth"])
            if current <= last_stamp + 1.0e-7:
                if watchdog_callback is not None:
                    watchdog_callback(
                        time.monotonic() - last_new_sample_wall,
                        current,
                    )
                continue
            if start is None:
                if current <= initial_stamp + 1.0e-7:
                    continue
                start = current
            last_stamp = current
            last_new_sample_wall = time.monotonic()
            (
                slam_position,
                slam_quaternion,
                slam_stamp,
                slam_time_match_method,
            ) = self.slam_pose_at(current)
            sample = {
                "sim_s": current,
                "truth_position": pose(self.latest["truth"])[0].tolist(),
                "truth_quaternion_xyzw": pose(self.latest["truth"])[1].tolist(),
                "slam_position": slam_position.tolist(),
                "slam_quaternion_xyzw": slam_quaternion.tolist(),
                "slam_stamp_s": slam_stamp,
                "slam_time_match_method": slam_time_match_method,
                "slam_raw_latest_stamp_s": stamp(self.latest["slam_odom"]),
                "odom_twist": [
                    self.latest["odom"].twist.twist.linear.x,
                    self.latest["odom"].twist.twist.linear.y,
                    self.latest["odom"].twist.twist.angular.z,
                ],
                "wheel_contacts": self.latest["status"].get(
                    "wheel_contacts", {}
                ),
                "wheel_actual_rad_s": self.latest["status"].get(
                    "wheel_actual_rad_s", {}
                ),
                "wheel_target_rad_s": self.latest["status"].get(
                    "wheel_target_rad_s", {}
                ),
                "steer_actual_rad": self.latest["status"].get(
                    "steer_actual_rad", {}
                ),
                "alignment_ready": self.latest["status"].get(
                    "alignment_ready"
                ),
                "status_simulation_time_s": self.latest["status"].get(
                    "simulation_time_s"
                ),
                "status": self.latest["status"],
            }
            if sample_callback is not None:
                sample_callback(sample)
            samples.append(sample)
            if current - start >= duration:
                return samples
        raise RuntimeError(f"simulation phase timed out at {duration}s")

    def wait_alignment(self, command, timeout_sim=15.0):
        if np.linalg.norm(np.asarray(command[:2])) < 1.0e-9 and abs(
            float(command[2])
        ) < 1.0e-9:
            return
        start = stamp(self.latest["truth"])
        deadline = time.monotonic() + 120.0
        while time.monotonic() < deadline:
            self.publish(command)
            rclpy.spin_once(self, timeout_sec=0.02)
            status = self.latest["status"]
            targets = status.get("wheel_target_rad_s", {})
            if (
                stamp(self.latest["truth"]) - start >= 0.25
                and
                bool(status.get("alignment_ready", False))
                and targets
                and any(abs(float(value)) > 1.0e-4 for value in targets.values())
            ):
                return
            if stamp(self.latest["truth"]) - start >= timeout_sim:
                raise RuntimeError(f"steering did not align for {command}")
        raise RuntimeError(f"alignment wall timeout for {command}")


def gui_script(name):
    result = subprocess.run(
        [
            sys.executable,
            str(ROOT / "tools/gui_link.py"),
            "run-file",
            "--file",
            str(ROOT / "tools" / name),
            "--allow-remote-exec",
            "--timeout",
            "120",
        ],
        cwd=ROOT,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
        timeout=150,
    )
    if result.returncode != 0:
        raise RuntimeError(f"{name}: {result.stdout}")


def interpolate_history_at_samples(samples, history):
    """Attach temporal estimates without reusing an unconverged old pose."""
    if not history:
        return samples
    ordered = sorted(history, key=lambda row: row["stamp_s"])
    stamps = [float(row["stamp_s"]) for row in ordered]
    for sample in samples:
        target = float(sample["sim_s"])
        index = bisect_left(stamps, target)
        if index < len(ordered) and abs(stamps[index] - target) <= 1.0e-12:
            left = right = ordered[index]
            alpha = 0.0
            span = 0.0
        elif 0 < index < len(ordered):
            left = ordered[index - 1]
            right = ordered[index]
            span = float(right["stamp_s"] - left["stamp_s"])
            alpha = (
                (target - float(left["stamp_s"])) / span
                if span > 0.0
                else 0.0
            )
        else:
            sample["slam_time_match_method"] = "REJECTED_NO_BRACKET"
            continue
        if span > 0.25:
            sample["slam_time_match_method"] = "REJECTED_TIME_GAP"
            continue
        position = (
            (1.0 - alpha) * np.asarray(left["position"], dtype=float)
            + alpha * np.asarray(right["position"], dtype=float)
        )
        q0 = np.asarray(left["quaternion"], dtype=float)
        q1 = np.asarray(right["quaternion"], dtype=float)
        q0 /= np.linalg.norm(q0)
        q1 /= np.linalg.norm(q1)
        dot = float(np.dot(q0, q1))
        if dot < 0.0:
            q1 = -q1
            dot = -dot
        dot = min(1.0, max(-1.0, dot))
        if dot > 0.9995:
            quaternion = (1.0 - alpha) * q0 + alpha * q1
            quaternion /= np.linalg.norm(quaternion)
        else:
            theta = math.acos(dot)
            quaternion = (
                math.sin((1.0 - alpha) * theta) / math.sin(theta) * q0
                + math.sin(alpha * theta) / math.sin(theta) * q1
            )
        sample["slam_position"] = position.tolist()
        sample["slam_quaternion_xyzw"] = quaternion.tolist()
        sample["slam_stamp_s"] = target
        sample["slam_time_match_method"] = "OFFLINE_INTERPOLATED"
        sample["slam_bracket_stamps_s"] = [
            float(left["stamp_s"]),
            float(right["stamp_s"]),
        ]
    return samples


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = RouteNode()
    try:
        node.wait_topics()
        node.publish((0.0, 0.0, 0.0))
        node.spin_for(0.3)
        node.reset_slam()
        node.spin_for(1.0, (0.0, 0.0, 0.0))

        phases = []
        commands = [
            ("START_HOLD", (0.0, 0.0, 0.0), 0.8),
            ("FORWARD", (0.40, 0.0, 0.0), 1.0),
            ("LATERAL", (0.0, 0.30, 0.0), 1.0),
            ("RETURN_LATERAL", (0.0, -0.30, 0.0), 1.0),
            ("HOLD_FOR_MAP", (0.0, 0.0, 0.0), 1.0),
            ("FINAL_STOP", (0.0, 0.0, 0.0), 0.8),
        ]
        for name, command, duration in commands:
            node.wait_alignment(command)
            samples = node.wait_sim_phase(duration, command)
            positions = np.asarray(
                [row["truth_position"] for row in samples], dtype=float
            )
            times = np.asarray([row["sim_s"] for row in samples])
            path_length = float(
                np.sum(np.linalg.norm(np.diff(positions[:, :2], axis=0), axis=1))
            )
            dt = float(times[-1] - times[0]) if len(times) > 1 else 0.0
            contacts = [
                wheel_contact_observed(row["status"])
                for row in samples
            ]
            loaded_contacts = [
                len(row["status"].get("wheel_contacts", {})) == 4
                and all(
                    bool(side.get("in_contact", False))
                    for side in row["status"]["wheel_contacts"].values()
                )
                for row in samples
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
            phases.append(
                json_safe({
                    "name": name,
                    "command": list(command),
                    "simulation_duration_s": dt,
                    "displacement_m": (
                        positions[-1, :2] - positions[0, :2]
                    ).tolist(),
                    "min_position_xy_m": positions[:, :2].min(axis=0).tolist(),
                    "max_position_xy_m": positions[:, :2].max(axis=0).tolist(),
                    "path_length_m": path_length,
                    "start_yaw_rad": yaw(samples[0]["truth_quaternion_xyzw"]),
                    "end_yaw_rad": yaw(samples[-1]["truth_quaternion_xyzw"]),
                    "yaw_delta_rad": math.atan2(
                        math.sin(
                            yaw(samples[-1]["truth_quaternion_xyzw"])
                            - yaw(samples[0]["truth_quaternion_xyzw"])
                        ),
                        math.cos(
                            yaw(samples[-1]["truth_quaternion_xyzw"])
                            - yaw(samples[0]["truth_quaternion_xyzw"])
                        ),
                    ),
                    "average_planar_speed_m_s": path_length / dt if dt > 0 else 0.0,
                    "max_tilt_rad": max(tilts) if tilts else None,
                    "four_wheel_contact_fraction": (
                        sum(contacts) / len(contacts) if contacts else 0.0
                    ),
                    "four_wheel_threshold_contact_fraction": (
                        sum(loaded_contacts) / len(loaded_contacts)
                        if loaded_contacts
                        else 0.0
                    ),
                    "contact_semantics": (
                        "in_contact OR number_of_contacts > 0; thresholded "
                        "load retained separately"
                    ),
                    "contact_side_fraction": {
                        side: (
                            sum(
                                bool(
                                    row["wheel_contacts"]
                                    .get(side, {})
                                    .get("in_contact", False)
                                )
                                for row in samples
                            )
                            / len(samples)
                            if samples
                            else 0.0
                        )
                        for side in ("fl", "fr", "rl", "rr")
                    },
                    "min_truth_z_m": min(
                        row["truth_position"][2] for row in samples
                    ),
                    "max_truth_z_m": max(
                        row["truth_position"][2] for row in samples
                    ),
                    "status_time_skew_max_s": max(
                        abs(
                            float(row["status_simulation_time_s"])
                            - float(row["sim_s"])
                        )
                        for row in samples
                        if row["status_simulation_time_s"] is not None
                    ),
                    "final_status": samples[-1]["status"],
                    "sample_count": len(samples),
                    "trajectory_samples": [
                        {
                            "sim_s": row["sim_s"],
                            "truth_position": row["truth_position"],
                            "truth_quaternion_xyzw": row[
                                "truth_quaternion_xyzw"
                            ],
                            "slam_position": row["slam_position"],
                            "slam_quaternion_xyzw": row[
                                "slam_quaternion_xyzw"
                            ],
                            "slam_stamp_s": row["slam_stamp_s"],
                            "wheel_contacts": row["wheel_contacts"],
                            "wheel_actual_rad_s": row[
                                "wheel_actual_rad_s"
                            ],
                            "wheel_target_rad_s": row[
                                "wheel_target_rad_s"
                            ],
                            "steer_actual_rad": row["steer_actual_rad"],
                            "alignment_ready": row["alignment_ready"],
                            "status_simulation_time_s": row[
                                "status_simulation_time_s"
                            ],
                        }
                        for row in samples
                    ],
                })
            )
            (OUTPUT / "RESULT.partial.json").write_text(
                json.dumps(
                    {
                        "status": "V015_MAPPING_ROUTE_IN_PROGRESS",
                        "phases": phases,
                        "topic_counts": node.counts,
                    },
                    indent=2,
                    allow_nan=False,
                )
                + "\n",
                encoding="utf-8",
            )
            node.publish((0.0, 0.0, 0.0))

        # Verify command timeout.
        node.spin_for(0.4, (0.25, 0.0, 0.0))
        timeout_deadline = time.monotonic() + 45.0
        timeout_observed = False
        while time.monotonic() < timeout_deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.latest["status"].get("state") == "COMMAND_TIMEOUT_STOPPED":
                timeout_observed = True
                break

        node.estop_publisher.publish(Bool(data=True))
        estop_deadline = time.monotonic() + 30.0
        estop_state = None
        while time.monotonic() < estop_deadline:
            node.publish((0.2, 0.0, 0.0))
            rclpy.spin_once(node, timeout_sec=0.02)
            estop_state = node.latest["status"].get("state")
            if estop_state == "EMERGENCY_STOPPED":
                break
        node.estop_publisher.publish(Bool(data=False))
        node.spin_for(0.5, (0.0, 0.0, 0.0))
        final_truth_position, final_quaternion = pose(node.latest["truth"])
        final_tilt = math.acos(
            max(
                -1.0,
                min(1.0, float(chassis_up(final_quaternion)[2])),
            )
        )
        result = {
            "schema": "S-ROS-FUSION-01-V015-3-MAPPING-ROUTE-RESULT-001",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "phases": phases,
            "timeout_observed": timeout_observed,
            "emergency_stop_state": estop_state,
            "final_command_zero": True,
            "final_truth_position_m": final_truth_position.tolist(),
            "final_tilt_rad": final_tilt,
            "topic_counts": node.counts,
            "runtime_mode": node.runtime_mode,
            "required_topics": list(node.required_topics),
            "trajectory_samples": [
                sample
                for phase in phases
                for sample in phase.get("trajectory_samples", [])
            ],
        }
        result["all_phases_inside_field"] = all(
            -6.15 < minimum[0] < 6.15
            and -4.15 < minimum[1] < 4.15
            and -6.15 < maximum[0] < 6.15
            and -4.15 < maximum[1] < 4.15
            for phase in phases
            for minimum, maximum in [
                (
                    phase["min_position_xy_m"],
                    phase["max_position_xy_m"],
                )
            ]
        ) and (-6.15 < final_truth_position[0] < 6.15) and (
            -4.15 < final_truth_position[1] < 4.15
        )
        checks = {
            "all_phases_inside_field": result["all_phases_inside_field"],
            "all_phases_contact": all(
                phase["four_wheel_contact_fraction"] > 0.75
                for phase in phases
            ),
            "upright": max(phase["max_tilt_rad"] or 0.0 for phase in phases)
            < math.radians(5.0),
            "forward_observed": next(
                phase for phase in phases if phase["name"] == "FORWARD"
            )["path_length_m"] > 0.15,
            "lateral_observed": next(
                phase for phase in phases if phase["name"] == "LATERAL"
            )["path_length_m"] > 0.1,
            "timeout_observed": timeout_observed,
            "emergency_stop_observed": estop_state == "EMERGENCY_STOPPED",
            "final_zero_command": True,
            "sensor_topic_counts_positive": all(
                node.counts[key] > 0
                for key in node.required_topics
            ),
        }
        result["camera_required"] = node.camera_required
        result["runtime_mode"] = node.runtime_mode
        result["required_topics"] = list(node.required_topics)
        result["checks"] = checks
        result["status"] = (
            "V015_MAPPING_ROUTE_PASS"
            if all(checks.values())
            else "V015_MAPPING_ROUTE_FAIL"
        )
        result = json_safe(result)
        (OUTPUT / "RESULT.json").write_text(
            json.dumps(result, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        print(json.dumps({
            "status": result["status"],
            "phases": len(phases),
            "timeout_observed": timeout_observed,
            "emergency_stop_state": estop_state,
            "final_truth_position_m": final_truth_position.tolist(),
        }))
    finally:
        node.publish((0.0, 0.0, 0.0))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
