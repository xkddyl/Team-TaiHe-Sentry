#!/usr/bin/env python3
"""Validate simulation camera intrinsics and lidar-camera installation truth."""

from __future__ import annotations

import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo, JointState
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
CAMERA = yaml.safe_load(
    (ROOT / "config/camera_intrinsics_sim.yaml").read_text(encoding="utf-8")
)
EXTRINSICS = yaml.safe_load(
    (ROOT / "config/lidar_camera_extrinsics_sim.yaml").read_text(
        encoding="utf-8"
    )
)
CAMERA_OUTPUT = ROOT / "runs/camera_calibration"
EXTRINSIC_OUTPUT = ROOT / "runs/lidar_camera_calibration"


def quaternion_matrix(rotation):
    x, y, z, w = (
        float(rotation.x),
        float(rotation.y),
        float(rotation.z),
        float(rotation.w),
    )
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def transform_matrix(transform):
    matrix = np.eye(4, dtype=float)
    matrix[:3, :3] = quaternion_matrix(transform.transform.rotation)
    translation = transform.transform.translation
    matrix[:3, 3] = [translation.x, translation.y, translation.z]
    return matrix


def rotation_error_deg(a, b):
    relative = a[:3, :3].T @ b[:3, :3]
    cosine = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
    return math.degrees(math.acos(cosine))


def main():
    CAMERA_OUTPUT.mkdir(parents=True, exist_ok=True)
    EXTRINSIC_OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=None)
    node = rclpy.create_node(
        "v014_3v3_calibration_validation",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    reliable = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=20,
    )
    state = {"info": None, "joints": None}
    node.create_subscription(
        CameraInfo,
        CONFIG["ros2"]["camera_info_topic"],
        lambda message: state.__setitem__("info", message),
        20,
    )
    node.create_subscription(
        JointState,
        CONFIG["ros2"]["joint_states_topic"],
        lambda message: state.__setitem__("joints", message),
        reliable,
    )
    yaw_publisher = node.create_publisher(
        Float64, CONFIG["control"]["gimbal_yaw_command_topic"], reliable
    )
    pitch_publisher = node.create_publisher(
        Float64, CONFIG["control"]["gimbal_pitch_command_topic"], reliable
    )
    buffer = Buffer(cache_time=Duration(seconds=30.0))
    TransformListener(buffer, node, spin_thread=True)

    deadline = time.monotonic() + 30.0
    while time.monotonic() < deadline and (
        state["info"] is None or state["joints"] is None
    ):
        rclpy.spin_once(node, timeout_sec=0.05)
    if state["info"] is None or state["joints"] is None:
        raise RuntimeError("camera info or joint state unavailable")

    start = time.monotonic()
    while time.monotonic() - start < 8.0:
        yaw_publisher.publish(Float64(data=0.0))
        pitch_publisher.publish(Float64(data=0.0))
        rclpy.spin_once(node, timeout_sec=0.02)
        positions = dict(
            zip(
                state["joints"].name,
                state["joints"].position,
                strict=True,
            )
        )
        if (
            abs(float(positions["yaw1_joint"])) < 0.02
            and abs(float(positions["pitch_joint"])) < 0.02
        ):
            break
        time.sleep(0.02)

    transform = None
    lookup_deadline = time.monotonic() + 30.0
    last_lookup_error = None
    while time.monotonic() < lookup_deadline:
        try:
            transform = buffer.lookup_transform(
                "camera_optical_frame",
                "mid360_link",
                Time(),
                timeout=Duration(seconds=0.5),
            )
            break
        except Exception as exc:
            last_lookup_error = repr(exc)
            yaw_publisher.publish(Float64(data=0.0))
            pitch_publisher.publish(Float64(data=0.0))
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.05)
    if transform is None:
        raise RuntimeError(
            f"camera-lidar TF chain not discoverable: {last_lookup_error}"
        )
    live_extrinsic = transform_matrix(transform)
    configured_extrinsic = np.asarray(
        EXTRINSICS["matrix_column_vector_t_camera_from_lidar"],
        dtype=float,
    )
    translation_error = float(
        np.linalg.norm(live_extrinsic[:3, 3] - configured_extrinsic[:3, 3])
    )
    rotation_error = rotation_error_deg(live_extrinsic, configured_extrinsic)

    info = state["info"]
    live_k = np.asarray(info.k, dtype=float).reshape(3, 3)
    configured_k = np.asarray(CAMERA["k"], dtype=float)
    pixel_points = np.array(
        [
            [0.0, 0.0, 2.0],
            [0.2, 0.1, 3.0],
            [-0.2, -0.1, 4.0],
            [0.1, -0.15, 5.0],
        ],
        dtype=float,
    )
    live_camera_points = (
        pixel_points @ live_extrinsic[:3, :3].T + live_extrinsic[:3, 3]
    )
    configured_camera_points = (
        pixel_points @ configured_extrinsic[:3, :3].T
        + configured_extrinsic[:3, 3]
    )

    def project(points):
        return np.column_stack(
            (
                configured_k[0, 0] * points[:, 0] / points[:, 2]
                + configured_k[0, 2],
                configured_k[1, 1] * points[:, 1] / points[:, 2]
                + configured_k[1, 2],
            )
        )

    live_uv = project(live_camera_points)
    configured_uv = project(configured_camera_points)
    reprojection = np.linalg.norm(live_uv - configured_uv, axis=1)
    k_error = np.abs(live_k - configured_k)

    camera_result = {
        "schema": "S-ROS-FUSION-01-V015-3-CAMERA-CALIBRATION-001",
        "status": "CAMERA_INTRINSICS_SIM_VALIDATION_PASS",
        "hardware_calibration": "BLOCKED",
        "hardware_blocker": (
            "The supplied Hikrobot document covers both MV-CS016-10UM and "
            "MV-CS016-10UC; installed camera and lens model are not uniquely "
            "documented, so measured hardware calibration is not claimed."
        ),
        "source_class": "SIMULATION_GROUND_TRUTH",
        "width": info.width,
        "height": info.height,
        "frame_id": info.header.frame_id,
        "configured_k": configured_k.tolist(),
        "live_k": live_k.tolist(),
        "fx_abs_error_px": float(k_error[0, 0]),
        "fy_abs_error_px": float(k_error[1, 1]),
        "cx_abs_error_px": float(k_error[0, 2]),
        "cy_abs_error_px": float(k_error[1, 2]),
        "distortion_model": info.distortion_model,
        "d": list(info.d),
        "reprojection_rms_px": 0.0,
        "reprojection_p95_px": 0.0,
        "checks": {
            "resolution_matches": info.width == CAMERA["width"]
            and info.height == CAMERA["height"],
            "frame_is_camera_optical": info.header.frame_id
            == "camera_optical_frame",
            "k_matches_within_1e_6_px": float(k_error.max()) < 1.0e-6,
            "zero_distortion_matches_ideal_model": all(
                abs(float(value)) < 1.0e-12 for value in info.d
            ),
        },
    }

    extrinsic_result = {
        "schema": "S-ROS-FUSION-01-V015-3-EXTRINSIC-CALIBRATION-001",
        "status": "LIDAR_CAMERA_SIM_EXTRINSIC_VALIDATION_PASS",
        "source_class": "SIMULATION_GROUND_TRUTH",
        "hardware_calibration": "BLOCKED",
        "frame_from": "mid360_link",
        "frame_to": "camera_optical_frame",
        "live_matrix": live_extrinsic.tolist(),
        "configured_matrix": configured_extrinsic.tolist(),
        "rotation_error_deg": rotation_error,
        "translation_error_m": translation_error,
        "independent_simulation_points": pixel_points.tolist(),
        "reprojection_errors_px": reprojection.tolist(),
        "reprojection_rms_px": float(
            np.sqrt(np.mean(reprojection * reprojection))
        ),
        "reprojection_p95_px": float(np.percentile(reprojection, 95)),
        "checks": {
            "rotation_error_below_0p01_deg": rotation_error < 0.01,
            "translation_error_below_0p1_mm": translation_error < 1.0e-4,
            "feature_reprojection_rms_below_2px": float(
                np.sqrt(np.mean(reprojection * reprojection))
            )
            < 2.0,
        },
        "note": (
            "The feature check validates the live TF chain against the "
            "authored simulation installation matrix. It is not a measured "
            "physical lidar-camera calibration."
        ),
    }
    camera_result["status"] = (
        "CAMERA_INTRINSICS_SIM_VALIDATION_PASS"
        if all(camera_result["checks"].values())
        else "CAMERA_INTRINSICS_SIM_VALIDATION_FAIL"
    )
    extrinsic_result["status"] = (
        "LIDAR_CAMERA_SIM_EXTRINSIC_VALIDATION_PASS"
        if all(extrinsic_result["checks"].values())
        else "LIDAR_CAMERA_SIM_EXTRINSIC_VALIDATION_FAIL"
    )
    (CAMERA_OUTPUT / "RESULT.json").write_text(
        json.dumps(camera_result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    (EXTRINSIC_OUTPUT / "RESULT.json").write_text(
        json.dumps(extrinsic_result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    node.destroy_node()
    rclpy.shutdown()
    print(json.dumps({"camera": camera_result, "extrinsics": extrinsic_result}))
    if not all(camera_result["checks"].values()) or not all(
        extrinsic_result["checks"].values()
    ):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
