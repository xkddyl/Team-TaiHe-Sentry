#!/usr/bin/env python3
"""Exercise gimbal and chassis motion while capturing real fusion products."""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64, String


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v015_2_dynamic_fusion/session_002"
SNAPSHOT = ROOT / "tools/capture_fusion_snapshot.py"


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def image_to_bgr(message):
    channels = {
        "rgb8": 3,
        "bgr8": 3,
        "rgba8": 4,
        "bgra8": 4,
    }[message.encoding]
    image = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(
        message.height, message.width, channels
    )
    if message.encoding == "rgb8":
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if message.encoding == "rgba8":
        return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
    if message.encoding == "bgra8":
        return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    return image


class DynamicFusionDriver(Node):
    def __init__(self):
        super().__init__("v014_2_dynamic_fusion_driver")
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=20,
        )
        self.yaw_publisher = self.create_publisher(
            Float64, "/sentry/gimbal_yaw_cmd", qos
        )
        self.pitch_publisher = self.create_publisher(
            Float64, "/sentry/gimbal_pitch_cmd", qos
        )
        self.cmd_publisher = self.create_publisher(
            Twist, "/sentry/cmd_vel", qos
        )
        self.control_status = None
        self.fusion_stats = None
        self.messages = {
            "raw": None,
            "camera_info": None,
            "overlay": None,
            "projection_only": None,
            "depth": None,
            "mask": None,
            "colored": None,
            "visible": None,
        }
        self.truth_samples = []
        self.create_subscription(
            String,
            "/sentry/control_status",
            lambda message: setattr(self, "control_status", json.loads(message.data)),
            qos,
        )
        self.create_subscription(
            String,
            "/sentry/fusion/lidar_projection/stats",
            lambda message: setattr(self, "fusion_stats", json.loads(message.data)),
            qos,
        )
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.create_subscription(
            Image,
            "/sentry/camera/image_raw",
            lambda message: self.messages.__setitem__("raw", message),
            sensor_qos,
        )
        self.create_subscription(
            CameraInfo,
            "/sentry/camera/camera_info",
            lambda message: self.messages.__setitem__("camera_info", message),
            sensor_qos,
        )
        self.create_subscription(
            Odometry,
            "/sentry/ground_truth/odom",
            self.on_truth,
            qos,
        )
        self.create_subscription(
            Image,
            "/sentry/fusion/lidar_projection/image",
            lambda message: self.messages.__setitem__("overlay", message),
            sensor_qos,
        )
        self.create_subscription(
            Image,
            "/sentry/fusion/sparse_depth/image",
            lambda message: self.messages.__setitem__("depth", message),
            sensor_qos,
        )
        self.create_subscription(
            Image,
            "/sentry/fusion/projection_only/image",
            lambda message: self.messages.__setitem__(
                "projection_only", message
            ),
            sensor_qos,
        )
        self.create_subscription(
            Image,
            "/sentry/fusion/sparse_depth/mask",
            lambda message: self.messages.__setitem__("mask", message),
            sensor_qos,
        )
        self.create_subscription(
            PointCloud2,
            "/sentry/fusion/colored_points",
            lambda message: self.messages.__setitem__("colored", message),
            sensor_qos,
        )
        self.create_subscription(
            PointCloud2,
            "/sentry/fusion/camera_visible_points",
            lambda message: self.messages.__setitem__("visible", message),
            sensor_qos,
        )

    def on_truth(self, message):
        self.truth_samples.append(
            {
                "stamp_s": stamp_seconds(message.header.stamp),
                "position": [
                    float(message.pose.pose.position.x),
                    float(message.pose.pose.position.y),
                    float(message.pose.pose.position.z),
                ],
                "twist": [
                    float(message.twist.twist.linear.x),
                    float(message.twist.twist.linear.y),
                    float(message.twist.twist.angular.z),
                ],
            }
        )
        if len(self.truth_samples) > 5000:
            del self.truth_samples[:1000]

    def publish_command(self, yaw, pitch, vx=0.0, vy=0.0, wz=0.0):
        self.yaw_publisher.publish(Float64(data=float(yaw)))
        self.pitch_publisher.publish(Float64(data=float(pitch)))
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(wz)
        self.cmd_publisher.publish(message)

    def spin_for(self, duration, yaw, pitch, vx=0.0, vy=0.0, wz=0.0):
        deadline = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < deadline:
            self.publish_command(yaw, pitch, vx, vy, wz)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.02)

    def wait_gimbal(self, yaw, pitch, timeout=20.0):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            self.publish_command(yaw, pitch)
            rclpy.spin_once(self, timeout_sec=0.03)
            status = self.control_status or {}
            actual = status.get("gimbal_actual_rad", {})
            if (
                abs(float(actual.get("yaw1_joint", 0.0)) - yaw) <= 0.035
                and abs(float(actual.get("pitch_joint", 0.0)) - pitch)
                <= 0.02
            ):
                return True
        return False

    def capture_state(self, name, yaw, pitch, vx, vy, wz):
        product_keys = (
            "raw",
            "overlay",
            "projection_only",
            "depth",
            "mask",
            "colored",
            "visible",
        )
        previous_stamps = {
            key: (
                stamp_seconds(self.messages[key].header.stamp)
                if self.messages[key] is not None
                else -1.0
            )
            for key in product_keys
        }
        self.truth_samples.clear()
        deadline = time.monotonic() + 120.0
        next_report = time.monotonic() + 5.0
        while rclpy.ok() and time.monotonic() < deadline:
            self.publish_command(yaw, pitch, vx, vy, wz)
            rclpy.spin_once(self, timeout_sec=0.02)
            products = {key: self.messages[key] for key in product_keys}
            if all(product is not None for product in products.values()):
                stamps = {
                    key: stamp_seconds(product.header.stamp)
                    for key, product in products.items()
                }
                fresh = all(
                    stamps[key] > previous_stamps[key] for key in product_keys
                )
                synchronized = (
                    max(stamps.values()) - min(stamps.values()) <= 0.21
                )
                stats = self.fusion_stats or {}
                stats_matches = (
                    stats.get("cloud_stamp_s") is not None
                    and abs(
                        float(stats["cloud_stamp_s"])
                        - stamps["colored"]
                    )
                    <= 0.21
                )
                if fresh and synchronized and stats_matches:
                    break
            if time.monotonic() >= next_report:
                values = {}
                for key in (
                    "overlay",
                    "projection_only",
                    "depth",
                    "mask",
                    "colored",
                    "visible",
                ):
                    message = self.messages[key]
                    values[key] = (
                        None
                        if message is None
                        else round(
                            stamp_seconds(message.header.stamp), 3
                        )
                    )
                print(
                    f"{name} waiting products={values} "
                    f"fusion_state={(self.fusion_stats or {}).get('state')} "
                    f"tf_failures={(self.fusion_stats or {}).get('tf_failures')}",
                    flush=True,
                )
                next_report = time.monotonic() + 5.0
            time.sleep(0.02)
        else:
            raise RuntimeError(f"timed out capturing dynamic state {name}")
        output = OUTPUT / name
        output.mkdir(parents=True, exist_ok=True)
        raw = image_to_bgr(self.messages["raw"])
        cv2.imwrite(str(output / "raw.png"), raw)
        overlay = image_to_bgr(self.messages["overlay"])
        depth = np.frombuffer(
            bytes(self.messages["depth"].data), dtype="<f4"
        ).reshape(
            self.messages["depth"].height,
            self.messages["depth"].width,
        )
        cv2.imwrite(str(output / "overlay.png"), overlay)
        projection_only = image_to_bgr(self.messages["projection_only"])
        cv2.imwrite(
            str(output / "projection_only.png"), projection_only
        )
        np.save(output / "sparse_depth.npy", depth)
        mask = np.frombuffer(
            bytes(self.messages["mask"].data), dtype=np.uint8
        ).reshape(
            self.messages["mask"].height,
            self.messages["mask"].width,
        )
        cv2.imwrite(str(output / "sparse_depth_mask.png"), mask)
        colored = point_cloud2.read_points_numpy(
            self.messages["colored"],
            field_names=("x", "y", "z", "rgb"),
            skip_nans=True,
        )
        np.save(output / "colored_points.npy", colored)
        visible = point_cloud2.read_points_numpy(
            self.messages["visible"],
            field_names=("x", "y", "z", "rgb"),
            skip_nans=True,
        )
        np.save(output / "camera_visible_points.npy", visible)
        record = {
            "raw_stamp_s": stamp_seconds(
                self.messages["raw"].header.stamp
            ),
            "overlay_stamp_s": stamp_seconds(
                self.messages["overlay"].header.stamp
            ),
            "depth_stamp_s": stamp_seconds(
                self.messages["depth"].header.stamp
            ),
            "projection_only_stamp_s": stamp_seconds(
                self.messages["projection_only"].header.stamp
            ),
            "mask_stamp_s": stamp_seconds(
                self.messages["mask"].header.stamp
            ),
            "cloud_stamp_s": stamp_seconds(
                self.messages["colored"].header.stamp
            ),
            "colored_point_count": int(len(colored)),
            "camera_visible_point_count": int(len(visible)),
            "raw_lidar_point_count": int(
                (self.fusion_stats or {}).get("point_count", 0)
            ),
            "sparse_depth_finite": int(np.isfinite(depth).sum()),
            "sparse_depth_min_m": (
                float(np.nanmin(depth)) if np.isfinite(depth).any() else None
            ),
            "sparse_depth_max_m": (
                float(np.nanmax(depth)) if np.isfinite(depth).any() else None
            ),
            "camera_info": {
                "stamp_s": stamp_seconds(
                    self.messages["camera_info"].header.stamp
                ),
                "width": int(self.messages["camera_info"].width),
                "height": int(self.messages["camera_info"].height),
                "frame_id": self.messages["camera_info"].header.frame_id,
                "distortion_model": self.messages["camera_info"].distortion_model,
                "k": [float(value) for value in self.messages["camera_info"].k],
                "d": [float(value) for value in self.messages["camera_info"].d],
                "r": [float(value) for value in self.messages["camera_info"].r],
                "p": [float(value) for value in self.messages["camera_info"].p],
            },
            "ground_truth_motion": ground_truth_summary(
                self.truth_samples
            ),
            "stats": self.fusion_stats,
        }
        (output / "snapshot.json").write_text(
            json.dumps(record, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        return record


def ground_truth_summary(samples):
    if len(samples) < 2:
        return {
            "sample_count": len(samples),
            "average_speed_m_s": None,
            "peak_speed_m_s": None,
            "planar_path_m": None,
        }
    times = np.asarray([row["stamp_s"] for row in samples], dtype=float)
    positions = np.asarray(
        [row["position"] for row in samples], dtype=float
    )
    steps = np.linalg.norm(np.diff(positions[:, :2], axis=0), axis=1)
    dt = np.diff(times)
    valid = dt > 1.0e-6
    speeds = steps[valid] / dt[valid]
    duration = float(times[-1] - times[0])
    return {
        "sample_count": len(samples),
        "duration_s": duration,
        "average_speed_m_s": (
            float(np.sum(steps) / np.sum(dt[valid]))
            if np.any(valid)
            else None
        ),
        "peak_speed_m_s": (
            float(np.percentile(speeds, 95)) if len(speeds) else None
        ),
        "planar_path_m": float(np.sum(steps)),
        "start_position_m": positions[0].tolist(),
        "end_position_m": positions[-1].tolist(),
    }


def capture(name):
    output = OUTPUT / name
    result = subprocess.run(
        [
            sys.executable,
            str(SNAPSHOT),
            "--output",
            str(output),
            "--timeout",
            "45",
        ],
        cwd=ROOT,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
        timeout=60,
    )
    (output / "capture.log").write_text(result.stdout, encoding="utf-8")
    if result.returncode != 0:
        raise RuntimeError(f"fusion snapshot failed for {name}: {result.stdout}")
    return json.loads((output / "snapshot.json").read_text(encoding="utf-8"))


def main():
    global OUTPUT
    parser = argparse.ArgumentParser()
    parser.add_argument("--session", default="session_002")
    args = parser.parse_args()
    OUTPUT = ROOT / "runs/v015_2_dynamic_fusion" / args.session
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = DynamicFusionDriver()
    records = []
    try:
        states = [
            ("01_static_zero", 0.0, 0.0, 0.0, 0.0, 0.0, 2.0),
            ("02_yaw_positive", 0.60, 0.0, 0.0, 0.0, 0.0, 0.0),
            ("02b_yaw_positive_limit", 1.40, 0.0, 0.0, 0.0, 0.0, 0.0),
            ("03_yaw_negative", -1.40, 0.0, 0.0, 0.0, 0.0, 0.0),
            ("04_pitch_positive", -1.40, 0.14, 0.0, 0.0, 0.0, 0.0),
            ("05_pitch_negative", -1.40, -0.14, 0.0, 0.0, 0.0, 0.0),
            ("06_yaw_and_pitch", -0.60, 0.14, 0.0, 0.0, 0.0, 0.0),
            ("07_chassis_forward_0p2", 0.0, 0.0, 0.20, 0.0, 0.0, 0.8),
            ("08_chassis_forward_0p3", 0.0, 0.0, 0.30, 0.0, 0.0, 1.0),
            ("09_chassis_forward_0p4", 0.0, 0.0, 0.40, 0.0, 0.0, 1.2),
            ("10_chassis_forward_0p5", 0.0, 0.0, 0.50, 0.0, 0.0, 1.5),
            ("11_chassis_lateral", 0.0, 0.0, 0.0, 0.15, 0.0, 0.8),
            ("12_chassis_rotate", 0.0, 0.0, 0.0, 0.0, 0.25, 0.8),
            ("13_combined_motion", 0.20, 0.08, 0.12, 0.0, 0.10, 0.8),
            ("14_final_safe_zero", 0.0, 0.0, 0.0, 0.0, 0.0, 2.0),
        ]
        for name, yaw, pitch, vx, vy, wz, duration in states:
            if vx == 0.0 and vy == 0.0 and wz == 0.0:
                goal_reached = node.wait_gimbal(yaw, pitch)
            else:
                goal_reached = True
            if duration > 0:
                node.spin_for(duration, yaw, pitch, vx, vy, wz)
            else:
                node.spin_for(0.2, yaw, pitch)
            snapshot = node.capture_state(
                name, yaw, pitch, vx, vy, wz
            )
            status = node.control_status or {}
            records.append(
                {
                    "state": name,
                    "command": {
                        "yaw_rad": yaw,
                        "pitch_rad": pitch,
                        "vx_m_s": vx,
                        "vy_m_s": vy,
                        "wz_rad_s": wz,
                    },
                    "gimbal_goal_reached": bool(goal_reached),
                    "control_status": status,
                    "snapshot": snapshot,
                }
            )
            (OUTPUT / "RESULT.partial.json").write_text(
                json.dumps(
                    {
                        "status": "DYNAMIC_FUSION_CAPTURE_IN_PROGRESS",
                        "records": records,
                    },
                    indent=2,
                    allow_nan=False,
                )
                + "\n",
                encoding="utf-8",
            )
            print(
                name,
                "visible=",
                snapshot["stats"].get("visible_colored_points"),
                "delta=",
                snapshot["stats"].get("image_delta_s"),
                flush=True,
            )
        node.spin_for(0.5, 0.0, 0.0, 0.0, 0.0, 0.0)
    finally:
        node.publish_command(0.0, 0.0, 0.0, 0.0, 0.0)
        rclpy.spin_once(node, timeout_sec=0.2)
        node.destroy_node()
        rclpy.shutdown()
    payload = {
        "schema": "S-ROS-FUSION-01-V015-3-DYNAMIC-FUSION-RESULT-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": "DYNAMIC_FUSION_CAPTURE_COMPLETE",
        "records": records,
        "final_command_zero": True,
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps({"status": payload["status"], "states": len(records)}))


if __name__ == "__main__":
    main()
