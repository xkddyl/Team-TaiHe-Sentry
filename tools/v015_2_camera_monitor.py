#!/usr/bin/env python3
"""Lightweight ROS 2 camera/LiDAR projection monitor."""

from __future__ import annotations

import json
import os
import signal
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/camera_monitor"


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


def depth_to_bgr(message):
    depth = np.frombuffer(bytes(message.data), dtype="<f4").reshape(
        message.height, message.width
    )
    finite = np.isfinite(depth)
    output = np.zeros((*depth.shape, 3), dtype=np.uint8)
    if finite.any():
        low, high = np.percentile(depth[finite], [2, 98])
        normalized = np.zeros_like(depth, dtype=np.float32)
        normalized[finite] = np.clip(
            (depth[finite] - low) / max(high - low, 1.0e-6), 0, 1
        )
        output = cv2.applyColorMap(
            (normalized * 255).astype(np.uint8), cv2.COLORMAP_TURBO
        )
        output[~finite] = 0
    return output, depth


class Monitor(Node):
    def __init__(self):
        super().__init__(
            "v015_2_camera_monitor",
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
        self.projection_only = None
        self.depth = None
        self.mask = None
        self.stats = {}
        self.joints = {}
        self.sequence = 0
        subscriptions = (
            (Image, "/sentry/fusion/camera_preview/image", "raw"),
            (Image, "/sentry/fusion/lidar_projection/image", "overlay"),
            (Image, "/sentry/fusion/projection_only/image", "projection_only"),
            (Image, "/sentry/fusion/sparse_depth/image", "depth"),
            (Image, "/sentry/fusion/sparse_depth/mask", "mask"),
        )
        for message_type, topic, key in subscriptions:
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

    def on_image(self, key, message):
        setattr(self, key, message)
        if key == "overlay":
            self.sequence += 1

    def on_stats(self, message):
        try:
            self.stats = json.loads(message.data)
        except json.JSONDecodeError:
            self.stats = {"state": "INVALID_STATS_JSON"}

    def on_joints(self, message):
        self.joints = dict(zip(message.name, message.position, strict=False))


def panel(image, title, size):
    canvas = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
    cv2.rectangle(canvas, (0, 0), (size[0], 28), (20, 20, 20), -1)
    cv2.putText(
        canvas,
        title,
        (10, 20),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (240, 240, 240),
        1,
        cv2.LINE_AA,
    )
    return canvas


def main():
    shutdown_event = threading.Event()

    def request_shutdown(_signum, _frame):
        shutdown_event.set()

    signal.signal(signal.SIGTERM, request_shutdown)
    signal.signal(signal.SIGINT, request_shutdown)
    rclpy.init()
    node = Monitor()
    mode = "overlay"
    alpha = 0.55
    display_radius = 1
    recording = False
    writer = None
    video_path = None
    manifest = []
    last_sequence = -1
    OUTPUT.mkdir(parents=True, exist_ok=True)
    window_name = "V015.2 LiDAR-Camera Fusion Monitor"
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)

    def watch_window_presence():
        try:
            from Xlib import display

            connection = display.Display()
            observed = False
            observed_at = None
            while not shutdown_event.is_set():
                present = False
                stack = [connection.screen().root]
                while stack and not present:
                    window = stack.pop()
                    try:
                        title = window.get_wm_name()
                        if isinstance(title, bytes):
                            title = title.decode("utf-8", errors="replace")
                        if window_name in (title or ""):
                            present = True
                            break
                        stack.extend(window.query_tree().children)
                    except Exception:
                        continue
                if present:
                    observed = True
                    observed_at = observed_at or time.monotonic()
                elif observed and time.monotonic() - observed_at > 1.0:
                    shutdown_event.set()
                    # Wake a main thread blocked in a GUI event call.
                    os.kill(os.getpid(), signal.SIGTERM)
                    time.sleep(2.0)
                    os._exit(0)
                time.sleep(0.2)
        except Exception:
            return

    threading.Thread(
        target=watch_window_presence,
        name="v015_2_window_presence_watchdog",
        daemon=True,
    ).start()
    try:
        while rclpy.ok() and not shutdown_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.03)
            if node.raw is None:
                continue
            try:
                if cv2.getWindowProperty(
                    window_name, cv2.WND_PROP_VISIBLE
                ) < 1:
                    break
            except cv2.error:
                break
            raw = image_to_bgr(node.raw)
            if node.projection_only is not None:
                points = image_to_bgr(node.projection_only)
            elif node.overlay is not None:
                points = image_to_bgr(node.overlay)
            else:
                points = np.zeros_like(raw)
            if points.shape[:2] != raw.shape[:2]:
                points = cv2.resize(
                    points, (raw.shape[1], raw.shape[0])
                )
            if display_radius > 1:
                points = cv2.dilate(
                    points,
                    np.ones(
                        (display_radius, display_radius), dtype=np.uint8
                    ),
                )
            blended = cv2.addWeighted(raw, 1.0 - alpha, points, alpha, 0.0)
            if mode == "raw":
                main_view = raw
            elif mode == "projection":
                main_view = points
            elif mode == "depth" and node.depth is not None:
                main_view, _ = depth_to_bgr(node.depth)
            else:
                main_view = blended
            left = panel(raw, "Camera raw", (640, 480))
            right = panel(main_view, mode.upper(), (640, 480))
            if node.depth is not None:
                depth, _ = depth_to_bgr(node.depth)
            else:
                depth = np.zeros((270, 360, 3), dtype=np.uint8)
            depth_panel = panel(depth, "Sparse depth", (360, 270))
            status = np.full((270, 920, 3), 18, dtype=np.uint8)
            yaw = node.joints.get("yaw1_joint", float("nan"))
            pitch = node.joints.get("pitch_joint", float("nan"))
            lines = [
                f"state={node.stats.get('state')}",
                f"visible={node.stats.get('visible_colored_points')} "
                f"ratio={node.stats.get('projection_ratio')}",
                f"image_dt={node.stats.get('image_delta_s')} s",
                f"fusion_hz={node.stats.get('effective_fusion_hz_wall')}",
                f"yaw={yaw:.4f} pitch={pitch:.4f}",
                f"calib={node.stats.get('calibration_mode')} "
                f"Kok={node.stats.get('calibration_k_matches_runtime')}",
                f"alpha={alpha:.2f} radius={display_radius}",
                "keys 1 raw 2 overlay 3 projection 4 depth",
                "+/- alpha  [/] radius  s save  r record  q quit",
            ]
            for index, line in enumerate(lines):
                cv2.putText(
                    status,
                    line,
                    (12, 28 + index * 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (220, 220, 220),
                    1,
                    cv2.LINE_AA,
                )
            bottom = np.hstack((depth_panel, status))
            canvas = np.vstack((np.hstack((left, right)), bottom))
            cv2.imshow(window_name, canvas)
            try:
                if (
                    cv2.getWindowProperty(
                        window_name,
                        cv2.WND_PROP_VISIBLE,
                    )
                    < 1
                ):
                    break
            except cv2.error:
                break
            key = cv2.waitKeyEx(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("1"):
                mode = "raw"
            elif key == ord("2"):
                mode = "overlay"
            elif key == ord("3"):
                mode = "projection"
            elif key == ord("4"):
                mode = "depth"
            elif key in (ord("+"), ord("=")):
                alpha = min(1.0, alpha + 0.05)
            elif key == ord("-"):
                alpha = max(0.0, alpha - 0.05)
            elif key == ord("["):
                display_radius = max(1, display_radius - 1)
            elif key == ord("]"):
                display_radius = min(9, display_radius + 1)
            elif key == ord("s"):
                stamp = f"{time.time_ns()}"
                cv2.imwrite(str(OUTPUT / f"monitor_{stamp}_raw.png"), raw)
                cv2.imwrite(str(OUTPUT / f"monitor_{stamp}_view.png"), canvas)
                (OUTPUT / f"monitor_{stamp}_stats.json").write_text(
                    json.dumps(node.stats, indent=2) + "\n",
                    encoding="utf-8",
                )
            elif key == ord("r"):
                recording = not recording
                if recording:
                    video_path = OUTPUT / f"monitor_{time.time_ns()}.mp4"
                    writer = cv2.VideoWriter(
                        str(video_path),
                        cv2.VideoWriter_fourcc(*"mp4v"),
                        10.0,
                        (canvas.shape[1], canvas.shape[0]),
                    )
                    manifest = []
                elif writer is not None:
                    writer.release()
                    writer = None
                    (OUTPUT / (video_path.stem + "_manifest.json")).write_text(
                        json.dumps(
                            {
                                "video": str(video_path),
                                "container_fps": 10.0,
                                "sensor_frames": len(manifest),
                                "frames": manifest,
                            },
                            indent=2,
                        )
                        + "\n",
                        encoding="utf-8",
                    )
            if recording and writer is not None and node.sequence != last_sequence:
                writer.write(canvas)
                manifest.append(
                    {
                        "encoded_index": len(manifest),
                        "raw_stamp": stamp_seconds(node.raw.header.stamp),
                        "fusion_stamp": stamp_seconds(
                            node.overlay.header.stamp
                        )
                        if node.overlay is not None
                        else None,
                        "wall_time": time.time(),
                        "stats": node.stats,
                    }
                )
                last_sequence = node.sequence
    finally:
        shutdown_event.set()
        if writer is not None:
            writer.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
