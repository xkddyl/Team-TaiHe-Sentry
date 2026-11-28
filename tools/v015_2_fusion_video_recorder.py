#!/usr/bin/env python3
"""Record real camera/projection frames without inserting fabricated frames."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "videos"


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def image_to_bgr(message):
    channels = {
        "rgb8": 3,
        "bgr8": 3,
        "rgba8": 4,
        "bgra8": 4,
        "mono8": 1,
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
    if channels == 1:
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    return image.copy()


class Recorder(Node):
    def __init__(self):
        super().__init__(
            "v015_2_fusion_video_recorder",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        best = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=2,
        )
        reliable = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.raw = None
        self.overlay = None
        self.projection = None
        self.depth = None
        self.stats = {}
        self.joints = {}
        self.truth_speed_m_s = None
        self.dirty = False
        for message_type, topic, key in (
            (Image, "/sentry/camera/image_raw", "raw"),
            (Image, "/sentry/fusion/lidar_projection/image", "overlay"),
            (Image, "/sentry/fusion/projection_only/image", "projection"),
            (Image, "/sentry/fusion/sparse_depth/image", "depth"),
        ):
            self.create_subscription(
                message_type,
                topic,
                lambda message, name=key: self.on_image(name, message),
                best,
            )
        self.create_subscription(
            String,
            "/sentry/fusion/lidar_projection/stats",
            self.on_stats,
            reliable,
        )
        self.create_subscription(
            JointState, "/sentry/joint_states", self.on_joints, reliable
        )
        self.create_subscription(
            Odometry,
            "/sentry/ground_truth/odom",
            self.on_truth,
            reliable,
        )

    def on_image(self, key, message):
        setattr(self, key, message)
        if key == "overlay":
            self.dirty = True

    def on_stats(self, message):
        self.stats = json.loads(message.data)

    def on_joints(self, message):
        self.joints = dict(zip(message.name, message.position, strict=False))

    def on_truth(self, message):
        linear = message.twist.twist.linear
        self.truth_speed_m_s = float(
            np.hypot(float(linear.x), float(linear.y))
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=120.0)
    parser.add_argument(
        "--output",
        type=Path,
        default=OUTPUT / "V015_2_HEADLESS_CAMERA_LIDAR_FUSION.mp4",
    )
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Recorder()
    writer = None
    frames = []
    started = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() - started < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
            if (
                not node.dirty
                or node.raw is None
                or node.overlay is None
                or node.projection is None
                or node.depth is None
            ):
                continue
            node.dirty = False
            message_stamps = {
                "raw": stamp_seconds(node.raw.header.stamp),
                "overlay": stamp_seconds(node.overlay.header.stamp),
                "projection": stamp_seconds(node.projection.header.stamp),
                "depth": stamp_seconds(node.depth.header.stamp),
            }
            if max(message_stamps.values()) - min(message_stamps.values()) > 0.21:
                continue
            raw = cv2.resize(
                image_to_bgr(node.raw), (720, 540), interpolation=cv2.INTER_AREA
            )
            projection = cv2.resize(
                image_to_bgr(node.overlay),
                (720, 540),
                interpolation=cv2.INTER_AREA,
            )
            depth = np.zeros((180, 360, 3), dtype=np.uint8)
            if node.depth is not None:
                depth_data = np.frombuffer(
                    bytes(node.depth.data), dtype="<f4"
                ).reshape(node.depth.height, node.depth.width)
                finite = np.isfinite(depth_data)
                if finite.any():
                    low, high = np.percentile(depth_data[finite], [2, 98])
                    normalized = np.zeros_like(depth_data)
                    normalized[finite] = np.clip(
                        (depth_data[finite] - low)
                        / max(high - low, 1.0e-6),
                        0,
                        1,
                    )
                    depth = cv2.applyColorMap(
                        (normalized * 255).astype(np.uint8),
                        cv2.COLORMAP_TURBO,
                    )
                    depth[~finite] = 0
                    depth = cv2.resize(depth, (360, 180))
            status = np.full((180, 1080, 3), 18, dtype=np.uint8)
            yaw = node.joints.get("yaw1_joint", float("nan"))
            pitch = node.joints.get("pitch_joint", float("nan"))
            for index, line in enumerate(
                [
                    f"rate_hz={node.stats.get('effective_fusion_hz_wall')}",
                    f"visible={node.stats.get('visible_colored_points')}",
                    f"image_dt={node.stats.get('image_delta_s')} s",
                    f"truth_speed={node.truth_speed_m_s} m/s",
                    f"yaw={yaw:.4f} pitch={pitch:.4f}",
                    f"calib={node.stats.get('calibration_mode')}",
                ]
            ):
                cv2.putText(
                    status,
                    line,
                    (12, 26 + index * 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.58,
                    (225, 225, 225),
                    1,
                    cv2.LINE_AA,
                )
            bottom = np.hstack((depth, status))
            frame = np.vstack((np.hstack((raw, projection)), bottom))
            if writer is None:
                writer = cv2.VideoWriter(
                    str(args.output),
                    cv2.VideoWriter_fourcc(*"mp4v"),
                    10.0,
                    (frame.shape[1], frame.shape[0]),
                )
            writer.write(frame)
            frames.append(
                {
                    "encoded_index": len(frames),
                    "raw_stamp_s": stamp_seconds(node.raw.header.stamp),
                    "overlay_stamp_s": stamp_seconds(node.overlay.header.stamp),
                    "projection_only_stamp_s": stamp_seconds(
                        node.projection.header.stamp
                    ),
                    "depth_stamp_s": stamp_seconds(node.depth.header.stamp),
                    "product_stamp_spread_s": (
                        max(message_stamps.values())
                        - min(message_stamps.values())
                    ),
                    "truth_speed_m_s": node.truth_speed_m_s,
                    "stats": node.stats,
                }
            )
    finally:
        if writer is not None:
            writer.release()
        manifest = {
            "schema": "S-ROS-FUSION-01-V015-3-FUSION-VIDEO-001",
            "video": str(args.output),
            "container_fps": 10.0,
            "real_sensor_frame_count": len(frames),
            "wall_duration_s": time.monotonic() - started,
            "frames": frames,
            "note": (
                "No repeated sensor frames or interpolated sensor frames are "
                "inserted; container FPS is not the measured sensor rate."
            ),
        }
        (args.output.with_suffix(".json")).write_text(
            json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
        )
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print(json.dumps({key: manifest[key] for key in manifest if key != "frames"}))
        if not frames:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
