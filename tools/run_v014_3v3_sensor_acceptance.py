#!/usr/bin/env python3
"""Validate camera, MID-360 surrogate, IMU, TF and fusion on the field."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage


ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/v014_3v3_sensors"


def image_array(message):
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}[message.encoding]
    image = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(
        message.height, message.width, channels
    )
    if channels == 4:
        image = image[..., :3]
    if message.encoding == "rgb8":
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return image


def cloud_summary(message):
    points = list(
        point_cloud2.read_points(
            message, field_names=("x", "y", "z"), skip_nans=True
        )
    )
    if not points:
        return {"count": 0}
    rows = np.asarray(points)
    xyz = np.column_stack(
        (
            np.asarray(rows["x"], dtype=float),
            np.asarray(rows["y"], dtype=float),
            np.asarray(rows["z"], dtype=float),
        )
    )
    ranges = np.linalg.norm(xyz, axis=1)
    valid = np.isfinite(ranges) & (ranges >= 0.09) & (ranges <= 40.0)
    valid_ranges = ranges[valid]
    if valid_ranges.size == 0:
        return {
            "count": int(len(xyz)),
            "valid_count": 0,
            "invalid_count": int(len(xyz)),
            "frame_id": message.header.frame_id,
            "stamp_s": float(message.header.stamp.sec)
            + message.header.stamp.nanosec * 1.0e-9,
        }
    return {
        "count": int(len(xyz)),
        "valid_count": int(valid_ranges.size),
        "invalid_count": int(len(xyz) - valid_ranges.size),
        "range_min_m": float(valid_ranges.min()),
        "range_median_m": float(np.median(valid_ranges)),
        "range_max_m": float(valid_ranges.max()),
        "frame_id": message.header.frame_id,
        "stamp_s": float(message.header.stamp.sec)
        + message.header.stamp.nanosec * 1.0e-9,
    }


def colored_cloud_summary(message):
    points = list(
        point_cloud2.read_points(
            message,
            field_names=("x", "y", "z", "rgb"),
            skip_nans=True,
        )
    )
    nonblack = 0
    rows = np.asarray(points)
    packed_values = np.asarray(rows["rgb"])
    for value in packed_values:
        packed = int(np.asarray(value, dtype=np.float32).view(np.uint32))
        if (
            (packed >> 16) & 0xFF
            or (packed >> 8) & 0xFF
            or packed & 0xFF
        ):
            nonblack += 1
    return {
        "count": int(len(points)),
        "nonblack_points": int(nonblack),
        "frame_id": message.header.frame_id,
    }


def json_safe(value):
    if isinstance(value, dict):
        return {str(key): json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    if isinstance(value, np.bool_):
        return bool(value)
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value



def observation_sample(message):
    """Describe original messages; no clock substitution or payload mutation."""
    from sentry_fusion.fusion_node import validate_image_layout
    from sentry_slam.preprocess import read_xyz_points

    def stamp_ns(stamp):
        if not 0 <= stamp.nanosec < 1_000_000_000:
            raise ValueError("invalid nanosecond field")
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    def finite(values):
        if not np.isfinite(np.asarray(values, dtype=float)).all():
            raise ValueError("nonfinite sensor fields")

    row = {"source_stamps_ns": [], "frame_ids": []}
    if isinstance(message, Clock):
        row["source_stamps_ns"] = [stamp_ns(message.clock)]
        return row
    if isinstance(message, TFMessage):
        if not message.transforms:
            raise ValueError("empty TF message")
        row["transforms"] = []
        for transform in message.transforms:
            if not transform.header.frame_id or not transform.child_frame_id:
                raise ValueError("TF parent/child frame missing")
            rotation, translation = transform.transform.rotation, transform.transform.translation
            finite([rotation.x, rotation.y, rotation.z, rotation.w,
                    translation.x, translation.y, translation.z])
            if np.linalg.norm([rotation.x, rotation.y, rotation.z, rotation.w]) < 1e-9:
                raise ValueError("zero TF quaternion")
            value = stamp_ns(transform.header.stamp)
            row["source_stamps_ns"].append(value)
            row["frame_ids"].append(transform.header.frame_id)
            row["transforms"].append({"parent": transform.header.frame_id,
                                      "child": transform.child_frame_id, "stamp_ns": value})
        return row
    if not message.header.frame_id:
        raise ValueError("sensor frame_id missing")
    row["source_stamps_ns"] = [stamp_ns(message.header.stamp)]
    row["frame_ids"] = [message.header.frame_id]
    if isinstance(message, Image):
        validate_image_layout(message)
        row.update(width=message.width, height=message.height,
                   encoding=message.encoding, step=message.step, bytes=len(message.data))
    elif isinstance(message, PointCloud2):
        xyz = read_xyz_points(message)
        count = int(np.isfinite(xyz).all(axis=1).sum())
        row.update(points=len(xyz), finite_points=count, nonfinite_points=len(xyz)-count,
                   point_step=message.point_step, row_step=message.row_step)
        if not count:
            raise ValueError("point cloud contains no finite XYZ")
    elif isinstance(message, CameraInfo):
        finite(list(message.k) + list(message.d) + list(message.r) + list(message.p))
        if message.width <= 0 or message.height <= 0 or message.k[0] <= 0 or message.k[4] <= 0:
            raise ValueError("CameraInfo dimensions or focal lengths invalid")
        row.update(width=message.width, height=message.height,
                   distortion_model=message.distortion_model, k=list(message.k), d=list(message.d))
    elif isinstance(message, Imu):
        finite([getattr(vector, axis) for vector in (message.angular_velocity, message.linear_acceleration)
                for axis in ("x", "y", "z")])
        finite(list(message.orientation_covariance) + list(message.angular_velocity_covariance)
               + list(message.linear_acceleration_covariance))
        if message.orientation_covariance[0] != -1:
            rotation = message.orientation
            finite([rotation.x, rotation.y, rotation.z, rotation.w])
            if np.linalg.norm([rotation.x, rotation.y, rotation.z, rotation.w]) < 1e-9:
                raise ValueError("IMU claims orientation with zero quaternion")
        row["orientation_available"] = bool(message.orientation_covariance[0] != -1)
    else:
        raise ValueError(f"unsupported observation type: {type(message).__name__}")
    return row


def observation_summary(samples, graph, expected_type, duration, static=False):
    """An empty graph, absent receipt, or malformed message never passes."""
    valid = [row for row in samples if "error" not in row]
    errors = [row["error"] for row in samples if "error" in row]
    wall = [row["receipt_monotonic_s"] for row in samples]
    # TF messages may combine stamps from several publishers: retain them in
    # JSONL; do not invent a single source clock for their aggregate rate.
    stamps = [row["source_stamps_ns"][0] for row in valid
              if len(set(row["source_stamps_ns"])) == 1]
    increasing = len(stamps) > 1 and all(b > a for a, b in zip(stamps, stamps[1:]))
    status = "ROS_MESSAGES_OBSERVED"
    if errors or (graph["types"] and expected_type not in graph["types"]):
        status = "FAIL"
    elif not graph["publishers"] or not valid or (not static and len(valid) < 2):
        status = "NOT_TESTED"
    return {"status": status, "count": len(samples), "valid_count": len(valid),
            "invalid_count": len(errors), "errors": errors[:10],
            "frame_ids": sorted({frame for row in valid for frame in row["frame_ids"]}),
            "first_source_stamps_ns": valid[0]["source_stamps_ns"] if valid else None,
            "last_source_stamps_ns": valid[-1]["source_stamps_ns"] if valid else None,
            "receipt_rate_over_window_hz": len(samples)/duration if samples else None,
            "receipt_interval_rate_hz": ((len(wall)-1)/(wall[-1]-wall[0])
                                         if len(wall)>1 and wall[-1]>wall[0] else None),
            "source_stamp_rate_hz": ((len(stamps)-1)*1e9/(stamps[-1]-stamps[0])
                                      if increasing and len(stamps)==len(valid) else None),
            "source_rate_note": "Only defined for a strictly increasing single-stamp sequence; no acquisition-rate claim",
            "duplicate_stamp_pairs": sum(b == a for a, b in zip(stamps, stamps[1:])),
            "backward_stamp_pairs": sum(b < a for a, b in zip(stamps, stamps[1:])),
            "graph": graph}


def observe_only(domain, duration, output, tf_topic=None):
    """Independent subscriber only: never creates motion/algorithm publishers."""
    from rclpy.serialization import serialize_message

    if not 0 <= domain <= 232 or not math.isfinite(duration) or not 0 < duration <= 300:
        raise ValueError("domain must be 0..232 and duration must be finite in (0, 300]")
    if tf_topic is not None and (not tf_topic.startswith("/") or any(c.isspace() for c in tf_topic)):
        raise ValueError("tf_topic must be an absolute ROS topic name")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    types = {"image": (Image, "sensor_msgs/msg/Image"),
             "camera_info": (CameraInfo, "sensor_msgs/msg/CameraInfo"),
             "lidar": (PointCloud2, "sensor_msgs/msg/PointCloud2"),
             "imu": (Imu, "sensor_msgs/msg/Imu"), "clock": (Clock, "rosgraph_msgs/msg/Clock"),
             "tf": (TFMessage, "tf2_msgs/msg/TFMessage"),
             "tf_static": (TFMessage, "tf2_msgs/msg/TFMessage")}
    topics = {key: CONFIG["ros2"][key + "_topic"] for key in types}
    overrides = {}
    if tf_topic is not None:
        topics["tf"] = tf_topic
        overrides["tf_topic"] = tf_topic
    samples = {key: [] for key in topics}
    first_messages = {}
    rclpy.init(args=[], domain_id=domain)
    node = rclpy.create_node("sentry_readonly_sensor_observer", enable_rosout=False,
                             start_parameter_services=False)
    stream = (output / "messages.jsonl").open("x", encoding="utf-8")

    def callback(key, message):
        row = {"topic": topics[key], "receipt_monotonic_s": time.monotonic()}
        try:
            row.update(observation_sample(message))
        except (ValueError, TypeError, AttributeError) as exc:
            row["error"] = str(exc)
        if key not in first_messages:
            data = serialize_message(message)
            filename = key + ".first.cdr"
            (output / filename).write_bytes(data)
            first_messages[key] = {"file": filename, "bytes": len(data),
                                   "sha256": hashlib.sha256(data).hexdigest()}
        samples[key].append(row)
        stream.write(json.dumps(row, allow_nan=False) + "\n")
        stream.flush()

    def endpoint(info):
        qos = info.qos_profile
        return {"node_name": info.node_name, "node_namespace": info.node_namespace,
                "topic_type": info.topic_type, "gid": list(info.endpoint_gid),
                "qos": {"reliability": qos.reliability.name, "durability": qos.durability.name,
                        "history": qos.history.name, "depth": qos.depth,
                        "deadline_ns": qos.deadline.nanoseconds,
                        "lifespan_ns": qos.lifespan.nanoseconds}}

    def graph():
        discovered = dict(node.get_topic_names_and_types())
        return {key: {"topic": topic, "types": discovered.get(topic, []),
                      "publishers": [endpoint(info) for info in node.get_publishers_info_by_topic(topic)],
                      "subscribers": [endpoint(info) for info in node.get_subscriptions_info_by_topic(topic)]}
                for key, topic in topics.items()}

    graph_snapshots = []
    observed_graph = {key: {"topic": topic, "types": [], "publishers": [], "subscribers": []}
                      for key, topic in topics.items()}

    def capture_graph():
        current = graph()
        graph_snapshots.append({"receipt_monotonic_s": time.monotonic(), "graph": current})
        for key, topic_graph in current.items():
            accumulated = observed_graph[key]
            accumulated["types"] = sorted(set(accumulated["types"]) | set(topic_graph["types"]))
            for role in ("publishers", "subscribers"):
                def identity(item):
                    gid = item["gid"]
                    return tuple(gid) if any(gid) else json.dumps(item, sort_keys=True)
                endpoints = {identity(item): item for item in accumulated[role]}
                endpoints.update({identity(item): item for item in topic_graph[role]})
                accumulated[role] = list(endpoints.values())
        return current

    started = time.monotonic()
    initial_graph = None
    try:
        for key, (message_type, _) in types.items():
            # Match tf2 TransformListener's reliable transient-local static
            # subscription so a late observer requests retained TF samples.
            qos = QoSProfile(depth=10,
                             reliability=(QoSReliabilityPolicy.RELIABLE if key == "tf_static"
                                          else QoSReliabilityPolicy.BEST_EFFORT),
                             durability=(QoSDurabilityPolicy.TRANSIENT_LOCAL if key == "tf_static"
                                         else QoSDurabilityPolicy.VOLATILE))
            node.create_subscription(message_type, topics[key],
                                     lambda message, key=key: callback(key, message), qos)
        initial_graph = capture_graph()
        next_graph_capture = time.monotonic() + 1.0
        while time.monotonic() - started < duration:
            rclpy.spin_once(node, timeout_sec=min(.1, max(0., duration-(time.monotonic()-started))))
            if time.monotonic() >= next_graph_capture:
                capture_graph()
                next_graph_capture = time.monotonic() + 1.0
        final_graph = capture_graph()
        elapsed = time.monotonic() - started
        summaries = {key: observation_summary(samples[key], observed_graph[key], types[key][1],
                                              elapsed, static=key == "tf_static") for key in topics}
        status = ("ROS_MESSAGES_OBSERVED" if all(row["status"] == "ROS_MESSAGES_OBSERVED"
                                               for row in summaries.values()) else "INCOMPLETE_OBSERVATION")
        result = {"status": status, "mode": "READ_ONLY_SUBSCRIBER", "pid": os.getpid(),
                  "ros_domain_id": domain, "observation_wall_duration_s": elapsed,
                  "source_sha": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
                  "configuration": "config/S_ROS_FUSION_01_V014_2.json",
                  "configuration_sha256": hashlib.sha256((ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_bytes()).hexdigest(),
                  "topic_overrides": overrides,
                  "initial_graph": initial_graph, "final_graph": final_graph,
                  "observed_graph": observed_graph, "graph_snapshots": graph_snapshots,
                  "graph_sample_interval_s": 1.0,
                  "topics": summaries, "first_messages": first_messages,
                  "all_discovered_topics": dict(node.get_topic_names_and_types()),
                  "limits": ["Graph endpoints are accumulated over the observation window by GID; snapshots preserve changes, but publishers shorter than the graph sampling interval can be missed",
                             "ROS graph endpoints identify node names and GIDs, not OS publisher PIDs or Isaac stage identity",
                             "Missing messages may reflect absent publishers, QoS, paused timeline or bridge failure; no scene state is assumed",
                             "No motion command, algorithm node, or simulator is started; source timestamps are unchanged",
                             "Receipt frequencies are independent subscriber observations, not hardware acquisition-rate proof"]}
        (output / "RESULT.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
        print(json.dumps(result))
        return 0 if status == "ROS_MESSAGES_OBSERVED" else 1
    finally:
        stream.close()
        node.destroy_node()
        rclpy.shutdown()


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=None)
    node = rclpy.create_node(
        "v014_3v3_sensor_acceptance",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    state = {
        "images": [],
        "camera_info": [],
        "lidar": [],
        "colored": [],
        "imu": [],
        "clock": [],
        "joints": [],
        "tf": [],
        "tf_static": [],
        "status": [],
    }
    best_effort = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=30,
    )
    reliable = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=30,
    )
    static = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=30,
    )
    subscribers = (
        (Image, CONFIG["ros2"]["image_topic"], "images", best_effort),
        (
            CameraInfo,
            CONFIG["ros2"]["camera_info_topic"],
            "camera_info",
            best_effort,
        ),
        (PointCloud2, CONFIG["ros2"]["lidar_topic"], "lidar", best_effort),
        (
            PointCloud2,
            CONFIG["ros2"]["colored_points_topic"],
            "colored",
            reliable,
        ),
        (Imu, CONFIG["ros2"]["imu_topic"], "imu", best_effort),
        (Clock, CONFIG["ros2"]["clock_topic"], "clock", best_effort),
        (
            JointState,
            CONFIG["ros2"]["joint_states_topic"],
            "joints",
            reliable,
        ),
        (TFMessage, CONFIG["ros2"]["tf_topic"], "tf", reliable),
        (
            TFMessage,
            CONFIG["ros2"]["tf_static_topic"],
            "tf_static",
            static,
        ),
        (
            String,
            CONFIG["ros2"]["control_status_topic"],
            "status",
            reliable,
        ),
    )
    for message_type, topic, key, qos in subscribers:
        node.create_subscription(
            message_type,
            topic,
            lambda message, key=key: (
                state[key].append(message),
                state[key].__delitem__(slice(0, -100)),
            ),
            qos,
        )
    yaw_publisher = node.create_publisher(
        Float64, CONFIG["control"]["gimbal_yaw_command_topic"], reliable
    )
    pitch_publisher = node.create_publisher(
        Float64, CONFIG["control"]["gimbal_pitch_command_topic"], reliable
    )
    command_publisher = node.create_publisher(
        Twist, CONFIG["control"]["command_topic"], reliable
    )

    def spin(duration):
        deadline = time.monotonic() + duration
        zero = Twist()
        while time.monotonic() < deadline:
            command_publisher.publish(zero)
            rclpy.spin_once(node, timeout_sec=0.02)

    def latest_joint(name):
        if not state["joints"]:
            return None
        message = state["joints"][-1]
        try:
            return float(message.position[list(message.name).index(name)])
        except (ValueError, IndexError):
            return None

    def move_joint(topic_publisher, joint_name, target, timeout=20.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            topic_publisher.publish(Float64(data=float(target)))
            command_publisher.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.02)
            actual = latest_joint(joint_name)
            if actual is not None and abs(actual - target) < 0.025:
                return actual
        raise RuntimeError(f"{joint_name} did not reach {target}")

    deadline = time.monotonic() + 45.0
    while time.monotonic() < deadline:
        ready = all(
            state[key]
            for key in (
                "images",
                "camera_info",
                "lidar",
                "colored",
                "imu",
                "clock",
                "joints",
                "tf",
                "tf_static",
            )
        )
        if ready:
            break
        command_publisher.publish(Twist())
        rclpy.spin_once(node, timeout_sec=0.05)
    if not all(
        state[key]
        for key in (
            "images",
            "camera_info",
            "lidar",
            "colored",
            "imu",
            "clock",
            "joints",
            "tf",
            "tf_static",
        )
    ):
        raise RuntimeError("required sensor topics did not become live")

    captures = []

    def capture(name):
        spin(0.6)
        image_message = state["images"][-1]
        image = image_array(image_message)
        path = OUTPUT / f"{name}.png"
        cv2.imwrite(str(path), image)
        captures.append(
            {
                "name": name,
                "image": str(path),
                "yaw1_joint_rad": latest_joint("yaw1_joint"),
                "pitch_joint_rad": latest_joint("pitch_joint"),
                "image_mean": float(np.mean(image.astype(np.float32))),
                "image_std": float(np.std(image.astype(np.float32))),
                "raw_cloud": cloud_summary(state["lidar"][-1]),
                "colored_cloud": colored_cloud_summary(state["colored"][-1]),
            }
        )

    move_joint(yaw_publisher, "yaw1_joint", 0.0)
    move_joint(pitch_publisher, "pitch_joint", 0.0)
    capture("A_FIELD_STATIC")
    move_joint(yaw_publisher, "yaw1_joint", math.radians(30.0))
    capture("B_YAW_PLUS_30")
    move_joint(yaw_publisher, "yaw1_joint", 0.0)
    capture("C_YAW_ZERO")
    move_joint(yaw_publisher, "yaw1_joint", math.radians(-30.0))
    capture("D_YAW_MINUS_30")
    move_joint(yaw_publisher, "yaw1_joint", 0.0)
    move_joint(pitch_publisher, "pitch_joint", math.radians(5.0))
    capture("E_PITCH_PLUS_5")
    move_joint(pitch_publisher, "pitch_joint", math.radians(-5.0))
    capture("F_PITCH_MINUS_5")
    move_joint(pitch_publisher, "pitch_joint", 0.0)

    tf_pairs = {
        (transform.header.frame_id, transform.child_frame_id)
        for key in ("tf", "tf_static")
        for message in state[key]
        for transform in message.transforms
    }
    camera_info = state["camera_info"][-1]
    last_imu = state["imu"][-1]
    last_clock = state["clock"][-1].clock
    clock_s = float(last_clock.sec) + last_clock.nanosec * 1.0e-9
    raw_clouds = [cloud_summary(message) for message in state["lidar"][-20:]]
    colored_clouds = [
        colored_cloud_summary(message) for message in state["colored"][-20:]
    ]
    static_difference = []
    base_image = cv2.imread(captures[0]["image"]).astype(np.int16)
    for capture_row in captures[1:]:
        image = cv2.imread(capture_row["image"]).astype(np.int16)
        static_difference.append(
            float(np.mean(np.abs(image - base_image)))
        )
    checks = {
        "camera_images_nonblank": all(
            row["image_std"] > 8.0 for row in captures
        ),
        "camera_info_valid": (
            camera_info.width > 0
            and camera_info.height > 0
            and camera_info.k[0] > 0.0
            and camera_info.p[0] > 0.0
        ),
        "camera_resolution_expected": (
            camera_info.width == 1440 and camera_info.height == 1080
        ),
        "yaw_changes_camera_image": (
            static_difference[0] > 1.0 and static_difference[2] > 1.0
        ),
        "pitch_changes_camera_image": (
            static_difference[3] > 0.3 and static_difference[4] > 0.3
        ),
        "lidar_nonempty_continuously": (
            len(raw_clouds) >= 5
            and all(row.get("valid_count", 0) > 1000 for row in raw_clouds)
        ),
        "lidar_field_ranges_plausible": all(
            0.09 <= row["range_min_m"] <= row["range_max_m"] <= 40.0
            for row in raw_clouds
        ),
        "colored_cloud_has_camera_colors": (
            len(colored_clouds) >= 5
            and all(row["count"] > 0 for row in colored_clouds)
            and any(row["nonblack_points"] > 0 for row in colored_clouds)
        ),
        "imu_numeric": all(
            math.isfinite(value)
            for value in (
                last_imu.linear_acceleration.x,
                last_imu.linear_acceleration.y,
                last_imu.linear_acceleration.z,
                last_imu.angular_velocity.x,
                last_imu.angular_velocity.y,
                last_imu.angular_velocity.z,
            )
        ),
        "tf_tree_complete": (
            ("world", "odom") in tf_pairs
            and ("world", "base_link") in tf_pairs
            and ("pitch_Link", "camera_link") in tf_pairs
            and ("yaw1_Link", "mid360_link") in tf_pairs
            and ("mid360_link", "imu_link") in tf_pairs
        ),
        "simulation_time_aligned": abs(
            clock_s
            - (
                last_imu.header.stamp.sec
                + last_imu.header.stamp.nanosec * 1.0e-9
            )
        )
        < 0.5,
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-SENSOR-001",
        "status": (
            "V014_2_FIELD_SENSOR_PASS"
            if all(checks.values())
            else "V014_2_FIELD_SENSOR_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "scene": CONFIG["scene"],
        "scene_sha256": CONFIG["scene_sha256"],
        "message_counts": {key: len(value) for key, value in state.items()},
        "captures": captures,
        "raw_clouds": raw_clouds,
        "colored_clouds": colored_clouds,
        "tf_pairs": [
            {"parent": parent, "child": child}
            for parent, child in sorted(tf_pairs)
        ],
        "camera_info": {
            "width": camera_info.width,
            "height": camera_info.height,
            "frame_id": camera_info.header.frame_id,
            "k": list(camera_info.k),
            "p": list(camera_info.p),
        },
        "last_imu": {
            "frame_id": last_imu.header.frame_id,
            "stamp_s": float(last_imu.header.stamp.sec)
            + last_imu.header.stamp.nanosec * 1.0e-9,
            "linear_acceleration_m_s2": [
                last_imu.linear_acceleration.x,
                last_imu.linear_acceleration.y,
                last_imu.linear_acceleration.z,
            ],
            "angular_velocity_rad_s": [
                last_imu.angular_velocity.x,
                last_imu.angular_velocity.y,
                last_imu.angular_velocity.z,
            ],
        },
        "last_clock_s": clock_s,
        "checks": checks,
        "scope": (
            "Real RTX camera, RTX LiDAR surrogate, PhysX IMU, ROS 2 TF and "
            "camera-colored PointCloud2 on the RMUL 2027 3V3 field. "
            "Non-repetitive Livox trajectory is not claimed."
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
    if "--observe-only" in sys.argv:
        parser = argparse.ArgumentParser(description="Read-only original Sentry sensor observation")
        parser.add_argument("--observe-only", action="store_true", required=True)
        parser.add_argument("--domain", type=int, required=True)
        parser.add_argument("--duration", type=float, default=20.0)
        parser.add_argument("--output", type=Path, required=True)
        parser.add_argument("--tf-topic", help="Observe an actual dynamic TF source topic instead of the configured default")
        args = parser.parse_args()
        raise SystemExit(observe_only(args.domain, args.duration, args.output, args.tf_topic))
    main()
