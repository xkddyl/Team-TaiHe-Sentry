"""Color real MID-360 points from contemporaneous camera pixels."""

from __future__ import annotations

import json
import math
import os
import struct
import time
from collections import deque
from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from scipy.spatial import ConvexHull
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from sentry_slam.preprocess import read_xyz_points, validate_cloud_layout
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException


PROJECT_ROOT = Path(
    os.environ.get("SENTRY_PROJECT_ROOT", Path(__file__).resolve().parents[3])
).resolve()


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def quaternion_matrix(rotation):
    x = float(rotation.x)
    y = float(rotation.y)
    z = float(rotation.z)
    w = float(rotation.w)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm < 1.0e-9:
        raise ValueError("invalid TF quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def transform_from_message(message):
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = quaternion_matrix(message.transform.rotation)
    translation = message.transform.translation
    matrix[:3, 3] = [translation.x, translation.y, translation.z]
    return matrix


def validate_image_layout(message):
    """Validate the ROS Image byte contract without copying its payload."""
    channels = {
        "rgb8": 3,
        "bgr8": 3,
        "rgba8": 4,
        "bgra8": 4,
        "mono8": 1,
    }.get(message.encoding)
    if channels is None:
        raise ValueError(f"unsupported camera encoding: {message.encoding}")
    if int(message.width) <= 0 or int(message.height) <= 0:
        raise ValueError("Image dimensions must be positive")
    row_payload = int(message.width) * channels
    row_step = int(message.step)
    if row_step < row_payload:
        raise ValueError(
            f"Image.step {row_step} is smaller than packed row {row_payload}"
        )
    expected_size = int(message.height) * row_step
    if len(message.data) != expected_size:
        raise ValueError(
            f"Image data has {len(message.data)} bytes; "
            f"expected exactly {expected_size} (height * step)"
        )
    return channels, row_step


def image_array(message):
    channels, row_step = validate_image_layout(message)
    row_payload = int(message.width) * channels
    rows = np.frombuffer(bytes(message.data), dtype=np.uint8)
    rows = rows.reshape(int(message.height), row_step)
    packed = rows[:, :row_payload]
    if channels == 1:
        return packed.reshape(int(message.height), int(message.width))
    return packed.reshape(
        int(message.height), int(message.width), channels
    )


def image_bgr(message):
    pixels = image_array(message)
    encoding = str(message.encoding)
    if encoding == "bgr8":
        return pixels.copy()
    if encoding == "rgb8":
        return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    if encoding == "bgra8":
        return cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR)
    if encoding == "rgba8":
        return cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGR)
    if encoding == "mono8":
        return cv2.cvtColor(pixels, cv2.COLOR_GRAY2BGR)
    raise ValueError(f"unsupported camera encoding: {encoding}")


def nearest_message(messages, target_stamp, maximum_delta):
    if not messages:
        return None, math.inf
    item = min(
        messages,
        key=lambda message: abs(
            stamp_seconds(message.header.stamp) - target_stamp
        ),
    )
    delta = abs(stamp_seconds(item.header.stamp) - target_stamp)
    return (item, delta) if delta <= maximum_delta else (None, delta)


def bounded_append(queue, value):
    """Append and report whether a bounded deque evicted an old item."""
    dropped = queue.maxlen is not None and len(queue) >= queue.maxlen
    queue.append(value)
    return dropped


def pack_rgb(rgb):
    rgb = np.asarray(rgb, dtype=np.uint32)
    packed = (
        ((rgb[:, 0] & 0xFF) << 16)
        | ((rgb[:, 1] & 0xFF) << 8)
        | (rgb[:, 2] & 0xFF)
    ).astype(np.uint32)
    return packed.view(np.float32)


def make_colored_cloud(
    header,
    xyz,
    packed_rgb,
    valid_color=None,
    visibility_state=None,
    uv=None,
    depth_m=None,
):
    cloud = PointCloud2()
    cloud.header = deepcopy(header)
    cloud.height = 1
    cloud.width = int(len(xyz))
    cloud.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
        PointField(
            name="valid_color",
            offset=16,
            datatype=PointField.UINT8,
            count=1,
        ),
        PointField(
            name="visibility_state",
            offset=17,
            datatype=PointField.UINT8,
            count=1,
        ),
    ]
    offset = 17
    if uv is not None:
        cloud.fields.extend(
            [
                PointField(
                    name="u",
                    offset=20,
                    datatype=PointField.FLOAT32,
                    count=1,
                ),
                PointField(
                    name="v",
                    offset=24,
                    datatype=PointField.FLOAT32,
                    count=1,
                ),
                PointField(
                    name="depth_m",
                    offset=28,
                    datatype=PointField.FLOAT32,
                    count=1,
                ),
            ]
        )
        point_step = 32
    else:
        point_step = 20
    cloud.is_bigendian = False
    cloud.point_step = point_step
    cloud.row_step = cloud.point_step * cloud.width
    names = ["x", "y", "z", "rgb", "valid_color", "visibility_state"]
    formats = ["<f4", "<f4", "<f4", "<f4", "u1", "u1"]
    offsets = [0, 4, 8, 12, 16, 17]
    if uv is not None:
        names.extend(["u", "v", "depth_m"])
        formats.extend(["<f4", "<f4", "<f4"])
        offsets.extend([20, 24, 28])
    dtype = np.dtype(
        {
            "names": names,
            "formats": formats,
            "offsets": offsets,
            "itemsize": point_step,
        }
    )
    data = np.zeros(cloud.width, dtype=dtype)
    data["x"] = xyz[:, 0]
    data["y"] = xyz[:, 1]
    data["z"] = xyz[:, 2]
    data["rgb"] = packed_rgb
    if valid_color is None:
        valid_color = np.zeros(len(xyz), dtype=np.uint8)
    data["valid_color"] = np.asarray(valid_color, dtype=np.uint8)
    if visibility_state is None:
        visibility_state = np.zeros(len(xyz), dtype=np.uint8)
    data["visibility_state"] = np.asarray(
        visibility_state, dtype=np.uint8
    )
    if uv is not None:
        uv_array = np.asarray(uv, dtype=np.float32)
        data["u"] = uv_array[:, 0]
        data["v"] = uv_array[:, 1]
        data["depth_m"] = np.asarray(depth_m, dtype=np.float32)
    cloud.data = data.tobytes()
    cloud.is_dense = False
    return cloud


class SentryFusionNode(Node):
    def __init__(self):
        super().__init__("sentry_fusion")
        self.declare_parameter("lidar_topic", "/sentry/lidar/points")
        self.declare_parameter("image_topic", "/sentry/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/sentry/camera/camera_info")
        self.declare_parameter(
            "output_topic", "/sentry/fusion/colored_points"
        )
        self.declare_parameter(
            "overlay_topic", "/sentry/fusion/lidar_projection/image"
        )
        self.declare_parameter(
            "projection_only_topic", "/sentry/fusion/projection_only/image"
        )
        self.declare_parameter(
            "projection_stats_topic",
            "/sentry/fusion/lidar_projection/stats",
        )
        self.declare_parameter("status_topic", "/sentry/fusion/status")
        self.declare_parameter("target_frame", "camera_optical_frame")
        self.declare_parameter("output_frame", "mid360_link")
        self.declare_parameter("reference_frame", "world")
        self.declare_parameter("calibration_mode", "opencalib_sim")
        self.declare_parameter(
            "opencalib_extrinsics_path",
            str(
                PROJECT_ROOT
                / "config/lidar_camera_extrinsics_opencalib_sim.yaml"
            ),
        )
        self.declare_parameter(
            "authoring_extrinsics_path",
            str(PROJECT_ROOT / "config/lidar_camera_extrinsics_sim.yaml"),
        )
        self.declare_parameter(
            "sparse_depth_topic", "/sentry/fusion/sparse_depth/image"
        )
        self.declare_parameter(
            "sparse_depth_mask_topic", "/sentry/fusion/sparse_depth/mask"
        )
        self.declare_parameter(
            "camera_visible_points_topic",
            "/sentry/fusion/camera_visible_points",
        )
        self.declare_parameter(
            "camera_intrinsics_path",
            str(
                PROJECT_ROOT
                / "config/camera_intrinsics_opencalib_sim.yaml"
            ),
        )
        self.declare_parameter(
            "projection_camera_info_topic",
            "/sentry/fusion/lidar_projection/camera_info",
        )
        self.declare_parameter(
            "camera_preview_topic", "/sentry/fusion/camera_preview/image"
        )
        self.declare_parameter(
            "camera_preview_info_topic",
            "/sentry/fusion/camera_preview/camera_info",
        )
        self.declare_parameter("projection_scale", 0.5)
        self.declare_parameter("max_camera_lidar_delta_s", 0.12)
        self.declare_parameter("max_tf_wait_s", 0.15)
        self.declare_parameter("tf_lookup_timeout_s", 0.15)
        self.declare_parameter("max_tf_lookup_lag_s", 0.20)
        self.declare_parameter("strict_temporal_mode", True)
        self.declare_parameter("minimum_range_m", 0.35)
        self.declare_parameter("maximum_range_m", 40.0)
        self.declare_parameter("occlusion_grid_px", 64)
        self.declare_parameter("occlusion_depth_tolerance_m", 0.20)
        self.declare_parameter("occlusion_min_support_points", 2)
        self.declare_parameter("occlusion_foreground_depth_span_m", 1.5)
        self.declare_parameter("occlusion_far_depth_gap_m", 0.8)
        self.declare_parameter("occlusion_silhouette_extension_ratio", 0.07)
        self.declare_parameter("occlusion_silhouette_boundary_px", 10)
        self.declare_parameter("occlusion_silhouette_min_points", 30)
        self.declare_parameter("projection_point_radius_px", 3)
        self.declare_parameter("minimum_visible_points", 20)
        self.declare_parameter("colorize_without_occlusion_filter", False)
        self.declare_parameter("max_tf_clock_skew_s", 0.5)
        self.declare_parameter("camera_k_match_tolerance_px", 1.0)
        self.declare_parameter("cloud_queue_maxlen", 60)
        self.declare_parameter("image_queue_maxlen", 5)
        self.declare_parameter("camera_info_queue_maxlen", 5)
        self.declare_parameter("max_clouds_per_callback", 1)

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=3,
        )
        image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        output_image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.images = deque(
            maxlen=int(self.get_parameter("image_queue_maxlen").value)
        )
        self.camera_infos = deque(
            maxlen=int(
                self.get_parameter("camera_info_queue_maxlen").value
            )
        )
        self.clouds = deque(
            maxlen=int(self.get_parameter("cloud_queue_maxlen").value)
        )
        self.tf_retry_stamps = set()
        self.buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.calibration_mode = str(
            self.get_parameter("calibration_mode").value
        )
        self.extrinsic_correction = np.eye(4, dtype=np.float64)
        intrinsics = yaml.safe_load(
            open(
                self.get_parameter("camera_intrinsics_path").value,
                encoding="utf-8",
            )
        )
        self.expected_k = np.asarray(intrinsics["k"], dtype=np.float64)
        self.expected_d = np.asarray(intrinsics["d"], dtype=np.float64)
        self.calibration_metadata = {
            "mode": self.calibration_mode,
            "correction_loaded": False,
        }
        if self.calibration_mode == "opencalib_sim":
            calibrated = self.load_extrinsic_matrix(
                self.get_parameter("opencalib_extrinsics_path").value
            )
            authored = self.load_extrinsic_matrix(
                self.get_parameter("authoring_extrinsics_path").value
            )
            authored_inverse = np.eye(4, dtype=np.float64)
            authored_inverse[:3, :3] = authored[:3, :3].T
            authored_inverse[:3, 3] = (
                -authored_inverse[:3, :3] @ authored[:3, 3]
            )
            self.extrinsic_correction = calibrated @ authored_inverse
            self.calibration_metadata = {
                "mode": self.calibration_mode,
                "correction_loaded": True,
                "authoring_matrix": authored.tolist(),
                "calibrated_matrix": calibrated.tolist(),
                "correction_matrix": self.extrinsic_correction.tolist(),
            }
        self.last_clock_ns = None
        self.static_transforms = {}
        self.create_subscription(
            Clock, "/clock", self.on_clock, sensor_qos
        )
        self.create_subscription(
            TFMessage, "/tf", self.on_tf, QoSProfile(
                reliability=QoSReliabilityPolicy.RELIABLE,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=100,
            )
        )
        self.create_subscription(
            TFMessage,
            "/tf_static",
            self.on_tf_static,
            QoSProfile(
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=100,
            ),
        )
        self.create_subscription(
            PointCloud2,
            self.get_parameter("lidar_topic").value,
            self.on_cloud,
            sensor_qos,
        )
        self.create_subscription(
            Image,
            self.get_parameter("image_topic").value,
            self.on_image,
            image_qos,
        )
        self.create_subscription(
            CameraInfo,
            self.get_parameter("camera_info_topic").value,
            self.on_camera_info,
            image_qos,
        )
        self.cloud_publisher = self.create_publisher(
            PointCloud2, self.get_parameter("output_topic").value, sensor_qos
        )
        self.overlay_publisher = self.create_publisher(
            Image,
            self.get_parameter("overlay_topic").value,
            output_image_qos,
        )
        self.projection_only_publisher = self.create_publisher(
            Image,
            self.get_parameter("projection_only_topic").value,
            output_image_qos,
        )
        self.camera_visible_points_publisher = self.create_publisher(
            PointCloud2,
            self.get_parameter("camera_visible_points_topic").value,
            output_image_qos,
        )
        self.sparse_depth_publisher = self.create_publisher(
            Image,
            self.get_parameter("sparse_depth_topic").value,
            output_image_qos,
        )
        self.sparse_depth_mask_publisher = self.create_publisher(
            Image,
            self.get_parameter("sparse_depth_mask_topic").value,
            output_image_qos,
        )
        self.projection_camera_info_publisher = self.create_publisher(
            CameraInfo,
            self.get_parameter("projection_camera_info_topic").value,
            output_image_qos,
        )
        self.camera_preview_publisher = self.create_publisher(
            Image,
            self.get_parameter("camera_preview_topic").value,
            output_image_qos,
        )
        self.camera_preview_info_publisher = self.create_publisher(
            CameraInfo,
            self.get_parameter("camera_preview_info_topic").value,
            output_image_qos,
        )
        self.status_publisher = self.create_publisher(
            String, self.get_parameter("status_topic").value, 10
        )
        self.projection_stats_publisher = self.create_publisher(
            String,
            self.get_parameter("projection_stats_topic").value,
            10,
        )
        self.stats = {
            "clouds_received": 0,
            "clouds_published": 0,
            "time_sync_rejections": 0,
            "tf_lookup_attempts": 0,
            "tf_retry_waits": 0,
            "tf_clock_skew_rejections": 0,
            "tf_failures": 0,
            "tf_warmup_failures": 0,
            "tf_failures_after_first_success": 0,
            "tf_transient_retries": 0,
            "tf_abandoned_frames": 0,
            "tf_clamped_lookups": 0,
            "max_tf_lookup_lag_s_observed": 0.0,
            "invalid_points_filtered": 0,
            "frustum_rejected_points": 0,
            "occlusion_rejected_points": 0,
            "occlusion_silhouette_rejected_points": 0,
            "occlusion_silhouette_unknown_points": 0,
            "occlusion_silhouette_degenerate_count": 0,
            "visible_colored_points": 0,
            "processing_ms": [],
            "publish_wall_times": [],
            "sync_failure_count": 0,
            "invalid_frame_count": 0,
            "exact_or_interpolated_tf_lookups": 0,
            "approximate_fallback_lookups": 0,
            "strict_tf_rejections": 0,
            "image_queue_dropped": 0,
            "camera_info_queue_dropped": 0,
            "cloud_queue_dropped": 0,
            "queue_head_rotations": 0,
            "queued_clouds_processed_per_callback_max": 0,
        }
        self.fusion_sequence = 0
        self.get_logger().info(
            "Sentry fusion ready; output frame=%s calibration=%s"
            % (
                self.get_parameter("output_frame").value,
                self.calibration_mode,
            )
        )

    @staticmethod
    def load_extrinsic_matrix(path):
        data = yaml.safe_load(open(path, encoding="utf-8"))
        matrix = np.asarray(
            data["matrix_column_vector_t_camera_from_lidar"],
            dtype=np.float64,
        )
        if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
            raise ValueError(f"invalid extrinsic matrix: {path}")
        return matrix

    def on_clock(self, message):
        stamp_ns = (
            int(message.clock.sec) * 1_000_000_000
            + int(message.clock.nanosec)
        )
        if (
            self.last_clock_ns is not None
            and stamp_ns + 500_000_000 < self.last_clock_ns
        ):
            self.buffer.clear()
            for transform in self.static_transforms.values():
                self.buffer.set_transform_static(transform, "v013_static_tf")
            self.images.clear()
            self.camera_infos.clear()
            self.clouds.clear()
            self.stats["clock_resets"] = self.stats.get("clock_resets", 0) + 1
        self.last_clock_ns = stamp_ns

    def on_tf_static(self, message):
        for transform in message.transforms:
            key = (
                transform.header.frame_id,
                transform.child_frame_id,
            )
            self.static_transforms[key] = transform
            self.buffer.set_transform_static(transform, "v013_static_tf")

    def on_tf(self, message):
        if self.last_clock_ns is not None and message.transforms:
            tolerance_ns = int(
                float(
                    self.get_parameter("max_tf_clock_skew_s").value
                )
                * 1_000_000_000
            )
            stamps_ns = [
                int(transform.header.stamp.sec) * 1_000_000_000
                + int(transform.header.stamp.nanosec)
                for transform in message.transforms
            ]
            if any(
                abs(stamp_ns - self.last_clock_ns) > tolerance_ns
                for stamp_ns in stamps_ns
            ):
                # After Stop/Play, queued transforms from the previous epoch
                # can arrive after the reset clock. Do not let a future stale
                # timestamp occupy tf2's cache and reject the new epoch.
                self.stats["tf_clock_skew_rejections"] += 1
                return
        for transform in message.transforms:
            self.buffer.set_transform(transform, "v013_dynamic_tf")

    def publish_status(self, extra):
        status = dict(self.stats)
        latencies = status.pop("processing_ms")
        status.update(extra)
        status["processing_ms_mean"] = (
            float(np.mean(latencies)) if latencies else None
        )
        status["processing_ms_p95"] = (
            float(np.percentile(latencies, 95)) if latencies else None
        )
        status["processing_ms_p50"] = (
            float(np.percentile(latencies, 50)) if latencies else None
        )
        status["processing_ms_p99"] = (
            float(np.percentile(latencies, 99)) if latencies else None
        )
        status["processing_samples"] = len(latencies)
        self.status_publisher.publish(
            String(data=json.dumps(status, separators=(",", ":")))
        )

    def lookup_transform_with_bounded_latest(
        self, reference_frame, target_frame, requested_time, timeout
    ):
        try:
            transform = self.buffer.lookup_transform(
                reference_frame,
                target_frame,
                requested_time,
                timeout=timeout,
            )
            self.stats["exact_or_interpolated_tf_lookups"] += 1
            try:
                latest_common = self.buffer.get_latest_common_time(
                    reference_frame, target_frame
                )
                quality = (
                    "EXACT_TIME"
                    if abs(
                        latest_common.nanoseconds
                        - requested_time.nanoseconds
                    )
                    <= 1
                    else "INTERPOLATED"
                )
            except Exception:
                quality = "INTERPOLATED"
            return transform, 0.0, quality
        except TransformException as first_error:
            if bool(self.get_parameter("strict_temporal_mode").value):
                self.stats["strict_tf_rejections"] += 1
                raise first_error
            try:
                latest = self.buffer.get_latest_common_time(
                    reference_frame, target_frame
                )
            except Exception:
                raise first_error
            requested_ns = requested_time.nanoseconds
            latest_ns = latest.nanoseconds
            if latest_ns <= 0 or latest_ns >= requested_ns:
                raise first_error
            lag_s = (requested_ns - latest_ns) * 1e-9
            if lag_s > float(
                self.get_parameter("max_tf_lookup_lag_s").value
            ):
                raise first_error
            transform = self.buffer.lookup_transform(
                reference_frame,
                target_frame,
                Time(
                    nanoseconds=latest_ns,
                    clock_type=requested_time.clock_type,
                ),
                timeout=Duration(seconds=0.0),
            )
            self.stats["tf_clamped_lookups"] += 1
            self.stats["max_tf_lookup_lag_s_observed"] = max(
                self.stats["max_tf_lookup_lag_s_observed"], lag_s
            )
            self.stats["approximate_fallback_lookups"] += 1
            return transform, lag_s, "APPROXIMATE_FALLBACK"

    def on_image(self, message):
        try:
            validate_image_layout(message)
        except ValueError as exc:
            self.stats["invalid_images_rejected"] = (
                self.stats.get("invalid_images_rejected", 0) + 1
            )
            self.publish_status({
                "state": "INVALID_IMAGE_DROPPED",
                "error": str(exc),
                "image_stamp_s": stamp_seconds(message.header.stamp),
            })
            return
        if bounded_append(self.images, message):
            self.stats["image_queue_dropped"] += 1
        self.try_process_queued_cloud()

    def on_camera_info(self, message):
        if bounded_append(self.camera_infos, message):
            self.stats["camera_info_queue_dropped"] += 1
        self.try_process_queued_cloud()

    def on_cloud(self, cloud):
        self.stats["clouds_received"] += 1
        try:
            validate_cloud_layout(cloud)
        except ValueError as exc:
            self.stats["invalid_clouds_rejected"] = self.stats.get("invalid_clouds_rejected", 0) + 1
            self.publish_status({
                "state": "INVALID_CLOUD_DROPPED", "error": str(exc),
                "stamp_s": stamp_seconds(cloud.header.stamp),
            })
            return
        if cloud.header.frame_id != "mid360_link":
            self.stats["invalid_frame_count"] += 1
        if bounded_append(self.clouds, cloud):
            self.stats["cloud_queue_dropped"] += 1
        self.try_process_queued_cloud()

    def try_process_queued_cloud(self):
        if not self.clouds or not self.images or not self.camera_infos:
            return
        max_delta = float(
            self.get_parameter("max_camera_lidar_delta_s").value
        )
        processed = 0
        max_processed = max(
            1,
            int(self.get_parameter("max_clouds_per_callback").value),
        )
        while self.clouds and processed < max_processed:
            earliest_image = stamp_seconds(
                min(
                    self.images,
                    key=lambda item: stamp_seconds(item.header.stamp),
                ).header.stamp
            )
            while self.clouds and (
                stamp_seconds(self.clouds[0].header.stamp)
                < earliest_image - max_delta
            ):
                dropped = self.clouds.popleft()
                dropped_stamp = stamp_seconds(dropped.header.stamp)
                if dropped_stamp in self.tf_retry_stamps:
                    self.tf_retry_stamps.discard(dropped_stamp)
                    self.stats["tf_abandoned_frames"] += 1
                    self.stats["tf_failures"] += 1
                    if self.stats["clouds_published"] > 0:
                        self.stats["tf_failures_after_first_success"] += 1
                    else:
                        self.stats["tf_warmup_failures"] += 1
                self.stats["time_sync_rejections"] += 1
            matched_index = None
            matched_values = None
            for index, cloud in enumerate(self.clouds):
                cloud_stamp = stamp_seconds(cloud.header.stamp)
                image, image_delta = nearest_message(
                    self.images, cloud_stamp, max_delta
                )
                info, info_delta = nearest_message(
                    self.camera_infos, cloud_stamp, max_delta
                )
                if image is not None and info is not None:
                    matched_index = index
                    matched_values = (
                        cloud,
                        image,
                        image_delta,
                        info,
                        info_delta,
                    )
                    break
            if matched_index is None:
                if processed == 0:
                    self.stats["sync_failure_count"] += 1
                    self.publish_status(
                        {
                            "state": "WAITING_FOR_SYNCHRONIZED_IMAGE",
                            "cloud_queue_depth": len(self.clouds),
                        }
                    )
                return
            cloud, image, image_delta, info, info_delta = matched_values
            del self.clouds[matched_index]
            success = self.process_cloud(
                cloud, image, image_delta, info, info_delta
            )
            if not success:
                if bounded_append(self.clouds, cloud):
                    self.stats["cloud_queue_dropped"] += 1
                self.stats["queue_head_rotations"] += 1
                return
            processed += 1
        self.stats["queued_clouds_processed_per_callback_max"] = max(
            self.stats["queued_clouds_processed_per_callback_max"],
            processed,
        )

    def process_cloud(self, cloud, image, image_delta, info, info_delta):
        started = time.monotonic()
        cloud_stamp = stamp_seconds(cloud.header.stamp)
        max_delta = float(
            self.get_parameter("max_camera_lidar_delta_s").value
        )
        target_frame = self.get_parameter("target_frame").value
        reference_frame = self.get_parameter("reference_frame").value
        tf_timeout = Duration(
            seconds=min(
                float(self.get_parameter("tf_lookup_timeout_s").value),
                float(self.get_parameter("max_tf_wait_s").value),
            )
        )
        self.stats["tf_lookup_attempts"] += 1
        try:
            world_from_camera, camera_lookup_lag, camera_tf_quality = (
                self.lookup_transform_with_bounded_latest(
                reference_frame,
                target_frame,
                Time.from_msg(image.header.stamp),
                timeout=tf_timeout,
            )
            )
            world_from_lidar, lidar_lookup_lag, lidar_tf_quality = (
                self.lookup_transform_with_bounded_latest(
                reference_frame,
                cloud.header.frame_id,
                Time.from_msg(cloud.header.stamp),
                timeout=tf_timeout,
            )
            )
        except TransformException as exc:
            self.stats["tf_transient_retries"] += 1
            self.tf_retry_stamps.add(cloud_stamp)
            if self.stats["clouds_published"] == 0:
                self.stats["tf_warmup_failures"] += 1
            else:
                self.stats["tf_failures_after_first_success"] += 0
            self.stats["last_tf_error"] = str(exc)
            self.stats["tf_retry_waits"] += 1
            return False

        self.tf_retry_stamps.discard(cloud_stamp)

        world_from_camera_matrix = transform_from_message(world_from_camera)
        world_from_lidar_matrix = transform_from_message(world_from_lidar)
        camera_from_world = np.eye(4, dtype=np.float64)
        camera_from_world[:3, :3] = world_from_camera_matrix[:3, :3].T
        camera_from_world[:3, 3] = (
            -camera_from_world[:3, :3]
            @ world_from_camera_matrix[:3, 3]
        )
        transform_matrix = (
            self.extrinsic_correction
            @ camera_from_world
            @ world_from_lidar_matrix
        )

        xyz_sensor = read_xyz_points(cloud)
        finite = np.isfinite(xyz_sensor).all(axis=1)
        range_m = np.linalg.norm(xyz_sensor, axis=1)
        minimum_range = float(
            self.get_parameter("minimum_range_m").value
        )
        range_ok = (
            (range_m >= minimum_range)
            & (range_m <= float(self.get_parameter("maximum_range_m").value))
        )
        self_rejected_points = int(
            (finite & (range_m < minimum_range)).sum()
        )
        base_valid = finite & range_ok
        self.stats["invalid_points_filtered"] += int(
            len(xyz_sensor) - base_valid.sum()
        )
        xyz_camera = np.full_like(xyz_sensor, np.nan)
        xyz_camera[base_valid] = (
            xyz_sensor[base_valid] @ transform_matrix[:3, :3].T
            + transform_matrix[:3, 3]
        )
        front = base_valid & (xyz_camera[:, 2] > 0.05)
        pixels = image_bgr(image)
        runtime_k = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        runtime_d = np.asarray(info.d, dtype=np.float64)
        k = (
            self.expected_k.copy()
            if self.calibration_mode == "opencalib_sim"
            else runtime_k.copy()
        )
        d = (
            np.asarray(self.expected_d, dtype=np.float64).copy()
            if self.calibration_mode == "opencalib_sim"
            else runtime_d.copy()
        )
        k_error = float(np.max(np.abs(runtime_k - self.expected_k)))
        expected_d = np.zeros(5, dtype=np.float64)
        expected_d[: min(len(self.expected_d), 5)] = self.expected_d[:5]
        runtime_d5 = np.zeros(5, dtype=np.float64)
        runtime_d5[: min(len(runtime_d), 5)] = runtime_d[:5]
        d_error = float(np.max(np.abs(runtime_d5 - expected_d)))
        k_tolerance = float(
            self.get_parameter("camera_k_match_tolerance_px").value
        )
        projected = np.full((len(xyz_camera), 2), np.nan)
        if np.count_nonzero(front):
            object_points = xyz_camera[front].reshape(-1, 1, 3)
            if np.any(np.abs(d) > 1.0e-12):
                uv, _ = cv2.projectPoints(
                    object_points,
                    np.zeros(3),
                    np.zeros(3),
                    k,
                    d,
                )
                uv = uv.reshape(-1, 2)
            else:
                uv = np.column_stack(
                    (
                        k[0, 0] * xyz_camera[front, 0]
                        / xyz_camera[front, 2]
                        + k[0, 2],
                        k[1, 1] * xyz_camera[front, 1]
                        / xyz_camera[front, 2]
                        + k[1, 2],
                    )
                )
            projected[front] = uv
        in_image = (
            front
            & (projected[:, 0] >= 0)
            & (projected[:, 0] < image.width)
            & (projected[:, 1] >= 0)
            & (projected[:, 1] < image.height)
        )
        self.stats["frustum_rejected_points"] += int(
            base_valid.sum() - in_image.sum()
        )
        points_in_front = int(front.sum())
        points_inside_image = int(in_image.sum())
        if self.get_parameter("colorize_without_occlusion_filter").value:
            visible = in_image
            visibility_state = np.where(
                in_image, 1, 0
            ).astype(np.uint8)
        else:
            grid = int(self.get_parameter("occlusion_grid_px").value)
            tolerance = float(
                self.get_parameter("occlusion_depth_tolerance_m").value
            )
            min_support = max(
                1,
                int(
                    self.get_parameter(
                        "occlusion_min_support_points"
                    ).value
                ),
            )
            visible = np.zeros(len(xyz_sensor), dtype=bool)
            visibility_state = np.zeros(
                len(xyz_sensor), dtype=np.uint8
            )
            image_indices = np.flatnonzero(in_image)
            if image_indices.size:
                grid = max(grid, 1)
                grid_u = np.floor(
                    projected[image_indices, 0] / grid
                ).astype(np.int64)
                grid_v = np.floor(
                    projected[image_indices, 1] / grid
                ).astype(np.int64)
                max_u = int(grid_u.max()) + 1
                keys = grid_v * max_u + grid_u
                unique_keys, inverse, counts = np.unique(
                    keys, return_inverse=True, return_counts=True
                )
                minimum_depth = np.full(
                    len(unique_keys), np.inf, dtype=np.float64
                )
                np.minimum.at(
                    minimum_depth,
                    inverse,
                    xyz_camera[image_indices, 2],
                )
                support = counts[inverse] >= min_support
                confident = np.zeros(len(xyz_sensor), dtype=bool)
                confident[image_indices[support]] = True
                visibility_state[in_image & confident] = 2
                visible[image_indices[support]] = (
                    xyz_camera[image_indices[support], 2]
                    <= minimum_depth[inverse[support]] + tolerance
                )
                visibility_state[visible] = 1
                depth_in_image = xyz_camera[image_indices, 2]
                nearest_depth = float(np.min(depth_in_image))
                near = depth_in_image <= (
                    nearest_depth
                    + float(
                        self.get_parameter(
                            "occlusion_foreground_depth_span_m"
                        ).value
                    )
                )
                far = depth_in_image >= (
                    nearest_depth
                    + float(
                        self.get_parameter(
                            "occlusion_far_depth_gap_m"
                        ).value
                    )
                )
                minimum_silhouette_points = int(
                    self.get_parameter(
                        "occlusion_silhouette_min_points"
                    ).value
                )
                if (
                    int(np.count_nonzero(near))
                    >= minimum_silhouette_points
                    and int(np.count_nonzero(far))
                    >= minimum_silhouette_points
                ):
                    near_pixels = projected[image_indices[near]]
                    try:
                        hull = ConvexHull(near_pixels)
                        polygon = np.round(
                            near_pixels[hull.vertices]
                        ).astype(np.int32)
                        mask = np.zeros(
                            (image.height, image.width),
                            dtype=np.uint8,
                        )
                        cv2.fillPoly(mask, [polygon], 255)
                        extension = max(
                            1,
                            int(
                                round(
                                    image.width
                                    * float(
                                        self.get_parameter(
                                            "occlusion_silhouette_extension_ratio"
                                        ).value
                                    )
                                )
                            ),
                        )
                        boundary = max(
                            0,
                            int(
                                self.get_parameter(
                                    "occlusion_silhouette_boundary_px"
                                ).value
                            ),
                        )
                        extended = cv2.dilate(
                            mask,
                            cv2.getStructuringElement(
                                cv2.MORPH_ELLIPSE,
                                (2 * extension + 1, 2 * extension + 1),
                            ),
                        )
                        distance = cv2.distanceTransform(
                            extended, cv2.DIST_L2, 5
                        )
                        far_indices = image_indices[far]
                        pixel_u = np.floor(
                            projected[far_indices, 0]
                        ).astype(int)
                        pixel_v = np.floor(
                            projected[far_indices, 1]
                        ).astype(int)
                        pixel_distance = distance[pixel_v, pixel_u]
                        core = pixel_distance > float(boundary)
                        ambiguous = (pixel_distance > 0.0) & ~core
                        visible[far_indices[core]] = False
                        visibility_state[far_indices[core]] = 2
                        visibility_state[far_indices[ambiguous]] = 0
                        self.stats[
                            "occlusion_silhouette_rejected_points"
                        ] = int(core.sum())
                        self.stats[
                            "occlusion_silhouette_unknown_points"
                        ] = int(ambiguous.sum())
                        self.stats[
                            "occlusion_silhouette_extension_px"
                        ] = extension
                        self.stats[
                            "occlusion_silhouette_polygon_area_px"
                        ] = float(
                            cv2.contourArea(polygon)
                        )
                    except Exception:
                        self.stats[
                            "occlusion_silhouette_degenerate_count"
                        ] += 1
            self.stats["occlusion_rejected_points"] += int(
                in_image.sum() - visible.sum()
            )
            self.stats["occlusion_unknown_points"] = int(
                (in_image & (visibility_state == 0)).sum()
            )
            self.stats["occlusion_confident_points"] = int(
                np.count_nonzero(in_image & (visibility_state != 0))
            )

        rgb = np.zeros((len(xyz_sensor), 3), dtype=np.uint8)
        visible_indices = np.flatnonzero(visible)
        if visible_indices.size:
            sample_u = np.clip(
                np.rint(projected[visible_indices, 0]).astype(np.int64),
                0,
                image.width - 1,
            )
            sample_v = np.clip(
                np.rint(projected[visible_indices, 1]).astype(np.int64),
                0,
                image.height - 1,
            )
            sampled_pixels = pixels[sample_v, sample_u][:, [2, 1, 0]]
            rgb[visible_indices] = sampled_pixels
        packed_rgb = pack_rgb(rgb[base_valid])
        output = make_colored_cloud(
            cloud.header,
            xyz_sensor[base_valid],
            packed_rgb,
            valid_color=np.any(rgb[base_valid] > 0, axis=1).astype(
                np.uint8
            ),
            visibility_state=visibility_state[base_valid],
        )
        output.header.frame_id = self.get_parameter("output_frame").value
        self.cloud_publisher.publish(output)

        overlay = pixels.copy()
        projection_scale = float(
            np.clip(
                float(self.get_parameter("projection_scale").value),
                0.1,
                1.0,
            )
        )
        projection_width = max(1, int(round(image.width * projection_scale)))
        projection_height = max(1, int(round(image.height * projection_scale)))
        if (projection_width, projection_height) != (
            image.width,
            image.height,
        ):
            overlay = cv2.resize(
                overlay,
                (projection_width, projection_height),
                interpolation=cv2.INTER_AREA,
            )
        scale_x = projection_width / image.width
        scale_y = projection_height / image.height
        projection_only = np.zeros_like(overlay)
        preview = pixels.copy()
        preview = cv2.resize(
            preview,
            (projection_width, projection_height),
            interpolation=cv2.INTER_AREA,
        )
        preview_message = Image()
        preview_message.header = deepcopy(image.header)
        preview_message.height = projection_height
        preview_message.width = projection_width
        preview_message.encoding = "bgr8"
        preview_message.is_bigendian = 0
        preview_message.step = int(preview.shape[1] * preview.shape[2])
        preview_message.data = preview.tobytes()
        self.camera_preview_publisher.publish(preview_message)
        preview_info = deepcopy(info)
        preview_info.header = deepcopy(image.header)
        preview_info.height = projection_height
        preview_info.width = projection_width
        preview_info.k[0] *= scale_x
        preview_info.k[2] *= scale_x
        preview_info.k[4] *= scale_y
        preview_info.k[5] *= scale_y
        preview_info.p[0] *= scale_x
        preview_info.p[2] *= scale_x
        preview_info.p[5] *= scale_y
        preview_info.p[6] *= scale_y
        self.camera_preview_info_publisher.publish(preview_info)
        visible_depths = xyz_camera[visible_indices, 2]
        if visible_depths.size:
            depth_min = float(np.min(visible_depths))
            depth_max = float(np.max(visible_depths))
            depth_span = max(depth_max - depth_min, 1.0e-6)
        else:
            depth_min = None
            depth_max = None
            depth_span = 1.0
        point_radius = max(
            1,
            int(
                round(
                    float(
                        self.get_parameter(
                            "projection_point_radius_px"
                        ).value
                    )
                    * projection_scale
                )
            ),
        )
        for index in visible_indices:
            u = int(round(projected[index, 0] * scale_x))
            v = int(round(projected[index, 1] * scale_y))
            normalized_depth = (
                float(xyz_camera[index, 2]) - depth_min
            ) / depth_span
            colormap_index = int(
                np.clip(round(normalized_depth * 255.0), 0, 255)
            )
            color = tuple(
                int(value)
                for value in cv2.applyColorMap(
                    np.array([[colormap_index]], dtype=np.uint8),
                    cv2.COLORMAP_TURBO,
                )[0, 0]
            )
            cv2.circle(
                overlay,
                (u, v),
                point_radius,
                color,
                -1,
                lineType=cv2.LINE_AA,
            )
            cv2.circle(
                projection_only,
                (u, v),
                point_radius,
                color,
                -1,
                lineType=cv2.LINE_AA,
            )
        overlay_message = Image()
        overlay_message.header = deepcopy(image.header)
        overlay_message.header.frame_id = target_frame
        overlay_message.height = overlay.shape[0]
        overlay_message.width = overlay.shape[1]
        overlay_message.encoding = "bgr8"
        overlay_message.is_bigendian = 0
        overlay_message.step = int(overlay.shape[1] * overlay.shape[2])
        overlay_message.data = overlay.tobytes()
        self.overlay_publisher.publish(overlay_message)
        projection_only_message = deepcopy(overlay_message)
        projection_only_message.data = projection_only.tobytes()
        self.projection_only_publisher.publish(projection_only_message)

        visible_xyz = xyz_sensor[visible]
        visible_rgb = pack_rgb(rgb[visible])
        visible_cloud = make_colored_cloud(
            cloud.header,
            visible_xyz,
            visible_rgb,
            valid_color=np.ones(len(visible_xyz), dtype=np.uint8),
            visibility_state=np.ones(
                len(visible_xyz), dtype=np.uint8
            ),
            uv=projected[visible],
            depth_m=xyz_camera[visible, 2],
        )
        visible_cloud.header.frame_id = self.get_parameter(
            "output_frame"
        ).value
        self.camera_visible_points_publisher.publish(visible_cloud)

        sparse_depth = np.full(
            (projection_height, projection_width),
            np.nan,
            dtype=np.float32,
        )
        if visible_indices.size:
            depth_u = np.clip(
                np.rint(
                    projected[visible_indices, 0] * scale_x
                ).astype(np.int64),
                0,
                projection_width - 1,
            )
            depth_v = np.clip(
                np.rint(
                    projected[visible_indices, 1] * scale_y
                ).astype(np.int64),
                0,
                projection_height - 1,
            )
            flat_pixels = depth_v * projection_width + depth_u
            unique_pixels, inverse_pixels = np.unique(
                flat_pixels, return_inverse=True
            )
            minimum_pixel_depth = np.full(
                len(unique_pixels), np.inf, dtype=np.float64
            )
            np.minimum.at(
                minimum_pixel_depth,
                inverse_pixels,
                visible_depths,
            )
            flat_depth = sparse_depth.reshape(-1)
            flat_depth[unique_pixels] = minimum_pixel_depth.astype(
                np.float32
            )
        depth_message = Image()
        depth_message.header = deepcopy(image.header)
        depth_message.header.frame_id = target_frame
        depth_message.height = projection_height
        depth_message.width = projection_width
        depth_message.encoding = "32FC1"
        depth_message.is_bigendian = 0
        depth_message.step = projection_width * 4
        depth_message.data = sparse_depth.astype(
            "<f4", copy=False
        ).tobytes()
        self.sparse_depth_publisher.publish(depth_message)
        sparse_depth_valid_pixels = int(np.isfinite(sparse_depth).sum())
        mask = np.where(
            np.isfinite(sparse_depth), 255, 0
        ).astype(np.uint8)
        mask_message = Image()
        mask_message.header = deepcopy(image.header)
        mask_message.header.frame_id = target_frame
        mask_message.height = projection_height
        mask_message.width = projection_width
        mask_message.encoding = "mono8"
        mask_message.is_bigendian = 0
        mask_message.step = projection_width
        mask_message.data = mask.tobytes()
        self.sparse_depth_mask_publisher.publish(mask_message)
        projection_info = deepcopy(info)
        projection_info.header = deepcopy(image.header)
        projection_info.height = projection_height
        projection_info.width = projection_width
        projection_info.k[0] *= scale_x
        projection_info.k[2] *= scale_x
        projection_info.k[4] *= scale_y
        projection_info.k[5] *= scale_y
        projection_info.p[0] *= scale_x
        projection_info.p[2] *= scale_x
        projection_info.p[5] *= scale_y
        projection_info.p[6] *= scale_y
        self.projection_camera_info_publisher.publish(projection_info)
        self.stats["clouds_published"] += 1
        self.fusion_sequence += 1
        now_wall = time.monotonic()
        self.stats["publish_wall_times"].append(now_wall)
        self.stats["publish_wall_times"] = self.stats[
            "publish_wall_times"
        ][-100:]
        wall_times = self.stats["publish_wall_times"]
        effective_fusion_hz = (
            (len(wall_times) - 1) / (wall_times[-1] - wall_times[0])
            if len(wall_times) > 1 and wall_times[-1] > wall_times[0]
            else 0.0
        )
        self.stats["visible_colored_points"] = int(visible.sum())
        elapsed_ms = (time.monotonic() - started) * 1000.0
        self.stats["processing_ms"].append(elapsed_ms)
        self.stats["processing_ms"] = self.stats["processing_ms"][-200:]
        processing_ms_mean = float(np.mean(self.stats["processing_ms"]))
        processing_ms_p95 = float(
            np.percentile(self.stats["processing_ms"], 95)
        )
        processing_ms_p50 = float(
            np.percentile(self.stats["processing_ms"], 50)
        )
        processing_ms_p99 = float(
            np.percentile(self.stats["processing_ms"], 99)
        )
        visible_count = int(visible.sum())
        unknown_count = int(
            (in_image & (visibility_state == 0)).sum()
        )
        confidence_rejected_count = int(
            (in_image & (visibility_state == 2)).sum()
        )
        if visible_count < int(
            self.get_parameter("minimum_visible_points").value
        ):
            state = "FUSION_LOW_VISIBLE_POINTS"
        else:
            state = "FUSION_OK"
        self.publish_status(
            projection_status := {
                "state": state,
                "fusion_id": int(self.fusion_sequence),
                "cloud_stamp_s": cloud_stamp,
                "image_stamp_s": stamp_seconds(image.header.stamp),
                "camera_info_stamp_s": stamp_seconds(info.header.stamp),
                "image_delta_s": image_delta,
                "camera_info_delta_s": info_delta,
                "point_count": int(len(xyz_sensor)),
                "visible_colored_points": visible_count,
                "colorized_points": visible_count,
                "camera_visible_point_count": int(len(visible_xyz)),
                "projection_only_point_count": visible_count,
                "original_points": int(len(xyz_sensor)),
                "valid_xyz_points": int(base_valid.sum()),
                "self_filtered_points": self_rejected_points,
                "points_in_front_of_camera": points_in_front,
                "points_inside_image": points_inside_image,
                "occluded_points": confidence_rejected_count,
                "occlusion_unknown_points": unknown_count,
                "occlusion_unknown_ratio": (
                    unknown_count / max(1, points_inside_image)
                ),
                "occlusion_depth_tolerance_m": tolerance
                if not self.get_parameter(
                    "colorize_without_occlusion_filter"
                ).value
                else None,
                "occlusion_neighborhood_grid_px": grid
                if not self.get_parameter(
                    "colorize_without_occlusion_filter"
                ).value
                else None,
                "occlusion_min_support_points": min_support
                if not self.get_parameter(
                    "colorize_without_occlusion_filter"
                ).value
                else None,
                "visibility_state_encoding": {
                    "0": "UNKNOWN_LOW_SUPPORT",
                    "1": "VISIBLE",
                    "2": "OCCLUDED",
                },
                "finite_xyz_points": int(finite.sum()),
                "range_valid_points": int(range_ok.sum()),
                "projection_ratio": (
                    visible_count / max(1, int(base_valid.sum()))
                ),
                "colorization_ratio": (
                    visible_count / max(1, points_inside_image)
                ),
                "projection_depth_min_m": depth_min,
                "projection_depth_max_m": depth_max,
                "sparse_depth_valid_pixels": sparse_depth_valid_pixels,
                "depth_mask_valid_pixels": sparse_depth_valid_pixels,
                "sparse_depth_valid_ratio": (
                    sparse_depth_valid_pixels
                    / max(1, projection_width * projection_height)
                ),
                "sparse_depth_encoding": "32FC1",
                "sparse_depth_invalid_value": "NaN",
                "projection_scale": projection_scale,
                "projection_width": projection_width,
                "projection_height": projection_height,
                "source_image_width": image.width,
                "source_image_height": image.height,
                "preview_width": projection_width,
                "preview_height": projection_height,
                "projection_color_mode": "TURBO_DEPTH",
                "projection_point_radius_px": point_radius,
                "cloud_frame": cloud.header.frame_id,
                "image_frame": image.header.frame_id,
                "tf_source": cloud.header.frame_id,
                "tf_target": target_frame,
                "tf_reference_frame": reference_frame,
                "tf_image_stamp_s": stamp_seconds(image.header.stamp),
                "tf_lidar_stamp_s": cloud_stamp,
                "calibration_mode": self.calibration_mode,
                "projection_uses_opencalib_intrinsics": (
                    self.calibration_mode == "opencalib_sim"
                ),
                "calibration_correction_loaded": bool(
                    self.calibration_metadata["correction_loaded"]
                ),
                "calibration_k_max_abs_error": k_error,
                "calibration_d_max_abs_error": d_error,
                "camera_k_match_tolerance_px": k_tolerance,
                "calibration_k_matches_runtime": k_error <= k_tolerance,
                "calibration_d_matches_runtime": d_error <= 1.0e-9,
                "effective_fusion_hz_wall": effective_fusion_hz,
                "processing_ms": elapsed_ms,
                "processing_ms_mean": processing_ms_mean,
                "processing_ms_p95": processing_ms_p95,
                "processing_ms_p50": processing_ms_p50,
                "processing_ms_p99": processing_ms_p99,
                "processing_samples": len(self.stats["processing_ms"]),
                "cloud_queue_depth": len(self.clouds),
                "image_queue_depth": len(self.images),
                "camera_info_queue_depth": len(self.camera_infos),
                "image_queue_dropped": self.stats["image_queue_dropped"],
                "camera_info_queue_dropped": self.stats[
                    "camera_info_queue_dropped"
                ],
                "cloud_queue_dropped": self.stats["cloud_queue_dropped"],
                "queue_head_rotations": self.stats[
                    "queue_head_rotations"
                ],
                "queued_clouds_processed_per_callback_max": self.stats[
                    "queued_clouds_processed_per_callback_max"
                ],
                "clouds_received": self.stats["clouds_received"],
                "clouds_published": self.stats["clouds_published"],
                "time_sync_rejections": self.stats[
                    "time_sync_rejections"
                ],
                "sync_failure_count": self.stats["sync_failure_count"],
                "tf_failures": self.stats["tf_failures"],
                "tf_warmup_failures": self.stats["tf_warmup_failures"],
                "tf_failures_after_first_success": self.stats[
                    "tf_failures_after_first_success"
                ],
                "tf_transient_retries": self.stats["tf_transient_retries"],
                "tf_abandoned_frames": self.stats["tf_abandoned_frames"],
                "tf_clamped_lookups": self.stats["tf_clamped_lookups"],
                "tf_quality_camera": camera_tf_quality,
                "tf_quality_lidar": lidar_tf_quality,
                "strict_temporal_mode": bool(
                    self.get_parameter("strict_temporal_mode").value
                ),
                "exact_or_interpolated_tf_lookups": self.stats[
                    "exact_or_interpolated_tf_lookups"
                ],
                "approximate_fallback_lookups": self.stats[
                    "approximate_fallback_lookups"
                ],
                "strict_tf_rejections": self.stats[
                    "strict_tf_rejections"
                ],
                "camera_tf_lookup_lag_s": camera_lookup_lag,
                "lidar_tf_lookup_lag_s": lidar_lookup_lag,
                "max_tf_lookup_lag_s_observed": self.stats[
                    "max_tf_lookup_lag_s_observed"
                ],
            }
        )
        self.projection_stats_publisher.publish(
            String(data=json.dumps(projection_status, separators=(",", ":")))
        )
        return True


def main(args=None):
    rclpy.init(args=args)
    node = SentryFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
