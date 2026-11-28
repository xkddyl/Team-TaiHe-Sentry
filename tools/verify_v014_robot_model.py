#!/usr/bin/env python3
"""Compare Isaac articulation feedback, ROS joint states and RobotModel URDF."""

from __future__ import annotations

import json
import math
import time
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from sensor_msgs.msg import JointState


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/robot_model"


def main():
    rclpy.init(args=None)
    node = rclpy.create_node("v014_robot_model_verifier")
    messages = []
    node.create_subscription(
        JointState,
        CONFIG["ros2"]["joint_states_topic"],
        messages.append,
        20,
    )
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline and not messages:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()
    if not messages:
        raise RuntimeError("no /sentry/joint_states sample received")
    ros = messages[-1]
    isaac = json.loads((OUTPUT / "ISAAC_ARTICULATION.json").read_text())
    urdf_root = ET.parse(
        ROOT / "models/Sentry_V015_2_RobotModel_light.urdf"
    ).getroot()
    urdf_joints = [joint.attrib["name"] for joint in urdf_root.findall("joint")]
    urdf_links = [link.attrib["name"] for link in urdf_root.findall("link")]
    rviz_text = (ROOT / "config/S_ROS_FUSION_01_V014_2.rviz").read_text()
    isaac_positions = dict(zip(isaac["names"], isaac["position"], strict=True))
    ros_positions = dict(zip(ros.name, ros.position, strict=True))
    common_names = sorted(set(isaac_positions) & set(ros_positions))
    differences = {
        name: abs(isaac_positions[name] - ros_positions[name])
        for name in common_names
    }
    non_wheel_differences = {
        name: value
        for name, value in differences.items()
        if not name.startswith("wheel_")
    }
    expected = set(CONFIG["active_joint_names"])
    checks = {
        "urdf_has_eleven_links": len(urdf_links) == 11,
        "urdf_has_ten_joints": len(urdf_joints) == 10,
        "urdf_joint_names_match": set(urdf_joints) == expected,
        "ros_joint_names_match": set(ros.name) == expected,
        "isaac_joint_names_match": set(isaac["names"]) == expected,
        "all_ten_positions_compared": len(common_names) == 10,
        "max_nonwheel_position_difference_below_0p005_rad": (
            max(non_wheel_differences.values()) <= 0.005
        ),
        "rviz_robot_model_enabled": (
            "Class: rviz_default_plugins/RobotModel" in rviz_text
            and "Description Source: File" in rviz_text
            and "Sentry_V015_2_RobotModel_light.urdf" in rviz_text
        ),
    }
    screenshot = OUTPUT / "RVIZ_DYNAMIC_VALIDATION.png"
    result = {
        "status": (
            "V015_2_ROBOT_MODEL_SYNC_PASS"
            if all(checks.values())
            else "V015_2_ROBOT_MODEL_SYNC_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "isaac_simulation_time_s": isaac["simulation_time_s"],
        "ros_stamp_s": ros.header.stamp.sec + ros.header.stamp.nanosec * 1.0e-9,
        "joint_names": common_names,
        "position_differences_rad": differences,
        "max_nonwheel_position_difference_rad": max(
            non_wheel_differences.values()
        ),
        "wheel_difference_note": (
            "Wheel position is a continuous joint sampled asynchronously "
            "between Isaac and ROS; wheel identity and commanded motion are "
            "validated separately."
        ),
        "urdf_links": urdf_links,
        "urdf_joints": urdf_joints,
        "screenshot": str(screenshot) if screenshot.is_file() else None,
        "checks": checks,
        "scope": (
            "RViz RobotModel uses actual exported link meshes and the measured "
            "live joint frames. The 10 active joint transforms are compared "
            "against direct Isaac Articulation feedback."
        ),
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
