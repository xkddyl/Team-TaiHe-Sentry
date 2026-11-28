"""Monitor camera, lidar, IMU and clock matching in simulation time."""

from __future__ import annotations

import json
import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2
from std_msgs.msg import String


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def nearest(items, target):
    if not items:
        return None, math.inf
    item = min(
        items, key=lambda value: abs(stamp_seconds(value.header.stamp) - target)
    )
    return item, abs(stamp_seconds(item.header.stamp) - target)


class SyncMonitor(Node):
    def __init__(self):
        super().__init__("sentry_sensor_sync_monitor")
        self.declare_parameter("max_delta_s", 0.12)
        self.declare_parameter(
            "status_topic", "/sentry/fusion/sync_status"
        )
        cloud_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=3,
        )
        image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.images = deque(maxlen=20)
        self.infos = deque(maxlen=20)
        self.imus = deque(maxlen=100)
        self.clocks = deque(maxlen=100)
        self.publisher = self.create_publisher(
            String, self.get_parameter("status_topic").value, 10
        )
        self.create_subscription(
            Image,
            "/sentry/camera/image_raw",
            lambda message: self.images.append(message),
            image_qos,
        )
        self.create_subscription(
            CameraInfo,
            "/sentry/camera/camera_info",
            lambda message: self.infos.append(message),
            image_qos,
        )
        self.create_subscription(
            Imu,
            "/sentry/imu",
            lambda message: self.imus.append(message),
            cloud_qos,
        )
        self.create_subscription(
            Clock,
            "/clock",
            lambda message: self.clocks.append(message),
            cloud_qos,
        )
        self.create_subscription(
            PointCloud2,
            "/sentry/lidar/points",
            self.on_cloud,
            cloud_qos,
        )
        self.accepted = 0
        self.rejected = 0
        self.deltas = {"image": [], "camera_info": [], "imu": [], "clock": []}

    def on_cloud(self, cloud):
        target = stamp_seconds(cloud.header.stamp)
        image, image_delta = nearest(self.images, target)
        info, info_delta = nearest(self.infos, target)
        imu, imu_delta = nearest(self.imus, target)
        clock = self.clocks[-1] if self.clocks else None
        clock_delta = (
            abs(stamp_seconds(clock.clock) - target) if clock else math.inf
        )
        maximum = float(self.get_parameter("max_delta_s").value)
        accepted = (
            image is not None
            and info is not None
            and imu is not None
            and clock is not None
            and max(
                image_delta, info_delta, imu_delta, clock_delta
            )
            <= maximum
        )
        if accepted:
            self.accepted += 1
            for name, value in (
                ("image", image_delta),
                ("camera_info", info_delta),
                ("imu", imu_delta),
                ("clock", clock_delta),
            ):
                self.deltas[name].append(float(value))
            self.deltas[name] = self.deltas[name][-500:]
            status = {
                "state": "SYNCHRONIZED",
                "cloud_stamp_s": target,
                "image_stamp_s": stamp_seconds(image.header.stamp),
                "camera_info_stamp_s": stamp_seconds(info.header.stamp),
                "imu_stamp_s": stamp_seconds(imu.header.stamp),
                "clock_stamp_s": stamp_seconds(clock.clock),
                "deltas_s": {
                    "image": image_delta,
                    "camera_info": info_delta,
                    "imu": imu_delta,
                    "clock": clock_delta,
                },
                "accepted_bundles": self.accepted,
                "rejected_bundles": self.rejected,
                "max_delta_s": maximum,
                "fused_frame_level": True,
                "deskew_status": "DESKEW_PENDING_POINT_TIMESTAMPS",
            }
        else:
            self.rejected += 1
            status = {
                "state": "SYNC_REJECT",
                "cloud_stamp_s": target,
                "deltas_s": {
                    "image": image_delta,
                    "camera_info": info_delta,
                    "imu": imu_delta,
                    "clock": clock_delta,
                },
                "accepted_bundles": self.accepted,
                "rejected_bundles": self.rejected,
                "max_delta_s": maximum,
            }
        self.publisher.publish(
            String(data=json.dumps(status, separators=(",", ":")))
        )


def main(args=None):
    rclpy.init(args=args)
    node = SyncMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
