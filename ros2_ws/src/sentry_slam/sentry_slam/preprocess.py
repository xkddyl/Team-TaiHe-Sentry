"""Filter raw MID-360 frame-level points into the robot base frame."""

from __future__ import annotations

import json
import math
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException
from tf2_msgs.msg import TFMessage


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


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
        ]
    )


def voxel_downsample(points, voxel_size):
    if len(points) == 0:
        return points
    keys = np.floor(points / voxel_size).astype(np.int64)
    _, indices = np.unique(keys, axis=0, return_index=True)
    return points[indices]


def make_cloud(frame_id, stamp, points):
    cloud = PointCloud2()
    cloud.header.stamp = stamp
    cloud.header.frame_id = frame_id
    cloud.height = 1
    cloud.width = int(len(points))
    cloud.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    cloud.is_bigendian = False
    cloud.point_step = 12
    cloud.row_step = cloud.point_step * cloud.width
    cloud.data = np.asarray(points, dtype="<f4").tobytes()
    cloud.is_dense = False
    return cloud


class PreprocessNode(Node):
    def __init__(self):
        super().__init__("sentry_slam_preprocess")
        self.declare_parameter("input_topic", "/sentry/lidar/points")
        self.declare_parameter("output_topic", "/sentry/slam/points_filtered")
        self.declare_parameter("status_topic", "/sentry/slam/preprocess_status")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("minimum_range_m", 0.35)
        self.declare_parameter("maximum_range_m", 25.0)
        self.declare_parameter("voxel_size_m", 0.08)
        self.declare_parameter("maximum_cloud_age_s", 0.50)
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=3,
        )
        self.buffer = Buffer(cache_time=Duration(seconds=30.0))
        reliable = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
        )
        self.create_subscription(TFMessage, "/tf", self.on_tf, reliable)
        static_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            TFMessage, "/tf_static", self.on_tf_static, static_qos
        )
        self.create_subscription(
            PointCloud2,
            self.get_parameter("input_topic").value,
            self.on_cloud,
            sensor_qos,
        )
        self.create_subscription(Clock, "/clock", self.on_clock, sensor_qos)
        self.publisher = self.create_publisher(
            PointCloud2,
            self.get_parameter("output_topic").value,
            sensor_qos,
        )
        self.status_publisher = self.create_publisher(
            String, self.get_parameter("status_topic").value, 10
        )
        self.frames = 0
        self.rejected_tf = 0
        self.rejected_stale = 0
        self.simulation_time_s = None
        self.last_status = None
        self.static_transforms = []

    def reset_buffer_for_new_epoch(self):
        # TRANSIENT_LOCAL static publishers are not expected to resend their
        # existing sample merely because this subscriber replaced its buffer.
        # Preserve the known static chain while dropping old dynamic samples.
        self.buffer = Buffer(cache_time=Duration(seconds=30.0))
        for transform in self.static_transforms:
            self.buffer.set_transform_static(
                transform, "v015_preprocess_static_replay"
            )

    def on_clock(self, message):
        current = stamp_seconds(message.clock)
        if (
            self.simulation_time_s is not None
            and current + 0.25 < self.simulation_time_s
        ):
            # A fresh Play epoch must not match old TF or old point-cloud data.
            self.reset_buffer_for_new_epoch()
            self.rejected_stale += 1
        self.simulation_time_s = current

    def on_tf(self, message):
        for transform in message.transforms:
            self.buffer.set_transform(transform, "v015_preprocess")

    def on_tf_static(self, message):
        for transform in message.transforms:
            self.static_transforms.append(transform)
            self.buffer.set_transform_static(
                transform, "v015_preprocess_static"
            )

    def on_cloud(self, cloud):
        started = time.monotonic()
        cloud_stamp = stamp_seconds(cloud.header.stamp)
        if (
            self.simulation_time_s is not None
            and cloud_stamp
            < self.simulation_time_s
            - float(self.get_parameter("maximum_cloud_age_s").value)
        ):
            self.rejected_stale += 1
            self.status_publisher.publish(
                String(
                    data=json.dumps(
                        {
                            "status": "STALE_CLOUD_DROPPED",
                            "cloud_stamp_s": cloud_stamp,
                            "sim_time_s": self.simulation_time_s,
                            "rejected_stale": self.rejected_stale,
                        }
                    )
                )
            )
            return
        try:
            transform_msg = self.buffer.lookup_transform(
                self.get_parameter("base_frame").value,
                cloud.header.frame_id,
                Time.from_msg(cloud.header.stamp),
                timeout=Duration(seconds=0.15),
            )
        except TransformException as exc:
            self.rejected_tf += 1
            self.status_publisher.publish(
                String(
                    data=json.dumps(
                        {
                            "status": "TF_WAIT",
                            "error": str(exc),
                            "rejected_tf": self.rejected_tf,
                            "rejected_stale": self.rejected_stale,
                            "sim_time_s": self.simulation_time_s,
                        }
                    )
                )
            )
            return
        points = point_cloud2.read_points_numpy(
            cloud, field_names=("x", "y", "z"), skip_nans=True
        ).astype(np.float64)
        finite = np.isfinite(points).all(axis=1)
        points = points[finite]
        rotation = quaternion_matrix(transform_msg.transform.rotation)
        translation = transform_msg.transform.translation
        offset = np.array([translation.x, translation.y, translation.z])
        base_points = points @ rotation.T + offset
        range_m = np.linalg.norm(base_points, axis=1)
        range_ok = (
            (range_m >= float(self.get_parameter("minimum_range_m").value))
            & (range_m <= float(self.get_parameter("maximum_range_m").value))
        )
        base_points = base_points[range_ok]
        # In this CAD's base_link axes, -Y is chassis-up. Local +Y values
        # greater than 0.08 m are the floor plane and would dominate scan ICP.
        ground = base_points[:, 1] > 0.08
        base_points = base_points[~ground]
        # The 0.35 m near-field cutoff is below the CAD-confirmed robot
        # envelope around the inverted MID-360 and its blind region.
        inside_robot = np.zeros(len(base_points), dtype=bool)
        filtered = voxel_downsample(
            base_points,
            float(self.get_parameter("voxel_size_m").value),
        )
        self.publisher.publish(
            make_cloud(
                self.get_parameter("base_frame").value,
                cloud.header.stamp,
                filtered,
            )
        )
        self.frames += 1
        elapsed_ms = (time.monotonic() - started) * 1000.0
        status = {
            "status": "OK",
            "frame": self.frames,
            "stamp_s": stamp_seconds(cloud.header.stamp),
            "raw_count": int(len(points)),
            "finite_count": int(finite.sum()),
            "range_count": int(range_ok.sum()),
            "self_filtered_count": int(inside_robot.sum()),
            "ground_removed_count": int(ground.sum()),
            "filtered_count": int(len(filtered)),
            "voxel_size_m": float(self.get_parameter("voxel_size_m").value),
            "processing_ms": elapsed_ms,
            "rejected_tf": self.rejected_tf,
            "rejected_stale": self.rejected_stale,
            "sim_time_s": self.simulation_time_s,
            "point_timestamps": "NOT_PRESENT_FRAME_LEVEL_ONLY",
        }
        self.last_status = status
        self.status_publisher.publish(String(data=json.dumps(status)))


def main(args=None):
    rclpy.init(args=args)
    node = PreprocessNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

