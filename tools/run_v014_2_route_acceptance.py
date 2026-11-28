#!/usr/bin/env python3
"""Run and record a complete safe RMUL 2027 3V3 field route."""

from __future__ import annotations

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
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image, Imu, JointState, PointCloud2
from std_msgs.msg import Bool, String


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v015_route"
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)


def stamp(message):
    return float(message.header.stamp.sec) + float(
        message.header.stamp.nanosec
    ) * 1.0e-9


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


class RouteNode(Node):
    def __init__(self):
        super().__init__(
            "v014_2_route_acceptance",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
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
            "imu": None,
            "image": None,
            "lidar": None,
        }
        self.counts = {key: 0 for key in self.latest}
        for name, message_type, topic, qos in (
            ("joint", JointState, "/sentry/joint_states", reliable),
            ("odom", Odometry, "/sentry/odom", reliable),
            ("truth", Odometry, "/sentry/ground_truth/odom", reliable),
            ("status", String, "/sentry/control_status", reliable),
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

    def update(self, key, message):
        if key == "status":
            message = json.loads(message.data)
        self.latest[key] = message
        self.counts[key] += 1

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
            if all(self.latest.values()):
                return
        missing = [key for key, value in self.latest.items() if value is None]
        raise RuntimeError(f"missing route topics: {missing}")

    def wait_sim_phase(self, duration, command):
        start = stamp(self.latest["truth"])
        wall_deadline = time.monotonic() + max(90.0, duration * 45.0 + 20.0)
        samples = []
        last_stamp = -math.inf
        while time.monotonic() < wall_deadline:
            self.publish(command)
            rclpy.spin_once(self, timeout_sec=0.02)
            current = stamp(self.latest["truth"])
            if current <= last_stamp + 1.0e-7:
                continue
            last_stamp = current
            samples.append(
                {
                    "sim_s": current,
                    "truth_position": pose(self.latest["truth"])[0].tolist(),
                    "truth_quaternion_xyzw": pose(self.latest["truth"])[1].tolist(),
                    "odom_twist": [
                        self.latest["odom"].twist.twist.linear.x,
                        self.latest["odom"].twist.twist.linear.y,
                        self.latest["odom"].twist.twist.angular.z,
                    ],
                    "status": self.latest["status"],
                }
            )
            if current - start >= duration:
                return samples
        raise RuntimeError(f"simulation phase timed out at {duration}s")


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


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = RouteNode()
    try:
        node.wait_topics()
        node.publish((0.0, 0.0, 0.0))
        node.spin_for(0.3)
        old_stamp = stamp(node.latest["truth"])
        gui_script("stop_v014_timeline.py")
        node.spin_for(2.0)
        (ROOT / "runtime/motion_stop.request").unlink(missing_ok=True)
        gui_script("play_v014_timeline.py")
        deadline = time.monotonic() + 40.0
        while time.monotonic() < deadline:
            node.publish((0.0, 0.0, 0.0))
            rclpy.spin_once(node, timeout_sec=0.05)
            current = stamp(node.latest["truth"])
            if current < old_stamp - 0.05 and current >= 0.25:
                break
        else:
            raise RuntimeError("route did not observe a fresh Play epoch")
        node.spin_for(1.0, (0.0, 0.0, 0.0))

        phases = []
        commands = [
            ("START_HOLD", (0.0, 0.0, 0.0), 0.8),
            ("START_EXIT", (0.30, 0.0, 0.0), 1.0),
            ("FORWARD", (0.40, 0.0, 0.0), 1.0),
            ("LATERAL", (0.0, 0.30, 0.0), 1.0),
            ("REVERSE", (-0.30, 0.0, 0.0), 1.0),
            ("RETURN_LATERAL", (0.0, -0.30, 0.0), 1.0),
            ("HOLD_FOR_LOOP", (0.0, 0.0, 0.0), 3.0),
            ("FINAL_STOP", (0.0, 0.0, 0.0), 0.8),
        ]
        for name, command, duration in commands:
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
                {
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
                    "final_status": samples[-1]["status"],
                    "sample_count": len(samples),
                }
            )
            node.publish((0.0, 0.0, 0.0))

        # Verify command timeout.
        node.spin_for(0.4, (0.25, 0.0, 0.0))
        timeout_deadline = time.monotonic() + 15.0
        timeout_observed = False
        while time.monotonic() < timeout_deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.latest["status"].get("state") == "COMMAND_TIMEOUT_STOPPED":
                timeout_observed = True
                break

        node.estop_publisher.publish(Bool(data=True))
        node.spin_for(0.5, (0.2, 0.0, 0.0))
        estop_state = node.latest["status"].get("state")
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
            "starting_exit_observed": next(
                phase for phase in phases if phase["name"] == "START_EXIT"
            )["path_length_m"] > 0.1,
            "lateral_observed": next(
                phase for phase in phases if phase["name"] == "LATERAL"
            )["path_length_m"] > 0.08,
            "rotation_observed": abs(
                next(
                    phase
                    for phase in phases
                    if phase["name"] == "ROTATE_IN_PLACE"
                )["yaw_delta_rad"]
            )
            > 0.1,
            "reverse_observed": next(
                phase for phase in phases if phase["name"] == "REVERSE_RECOVERY"
            )["path_length_m"] > 0.08,
            "timeout_observed": timeout_observed,
            "emergency_stop_observed": estop_state == "EMERGENCY_STOPPED",
            "final_zero_command": True,
            "sensor_topic_counts_positive": all(
                node.counts[key] > 0
                for key in ("image", "lidar", "imu", "joint", "odom", "truth")
            ),
        }
        result["checks"] = checks
        result["status"] = (
            "V015_MAPPING_ROUTE_PASS"
            if all(checks.values())
            else "V015_MAPPING_ROUTE_FAIL"
        )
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
