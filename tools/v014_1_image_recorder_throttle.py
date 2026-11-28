#!/usr/bin/env python3
"""Republish selected Image streams at a bounded rate for rosbag recording."""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import Image


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runtime/image_recorder_throttle.json"


def stamp(message):
    return (
        float(message.header.stamp.sec)
        + float(message.header.stamp.nanosec) * 1.0e-9
    )


class Throttle(Node):
    def __init__(self):
        super().__init__("v014_1_image_recorder_throttle")
        self.declare_parameter("minimum_period_s", 1.0)
        self.declare_parameter("preview_width", 720)
        self.declare_parameter("preview_height", 540)
        incoming = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=2,
        )
        outgoing = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.image_publishers = {
            "/sentry/camera/image_raw": self.create_publisher(
                Image,
                "/v014_1_record/camera/image_preview_720x540",
                outgoing,
            ),
            "/sentry/fusion/lidar_projection/image": self.create_publisher(
                Image,
                "/v014_1_record/fusion/lidar_projection/image_preview_720x540",
                outgoing,
            ),
        }
        self.last = {}
        self.counts = {key: 0 for key in self.image_publishers}
        for topic in self.image_publishers:
            self.create_subscription(
                Image,
                topic,
                lambda message, topic=topic: self.on_image(topic, message),
                incoming,
            )

    def on_image(self, topic, message):
        current = stamp(message)
        minimum = float(self.get_parameter("minimum_period_s").value)
        previous = self.last.get(topic)
        if previous is not None and current - previous < minimum:
            return
        self.last[topic] = current
        self.counts[topic] += 1
        channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}[
            message.encoding
        ]
        image = np.frombuffer(message.data, dtype=np.uint8).reshape(
            message.height, message.width, channels
        )
        preview = cv2.resize(
            image,
            (
                int(self.get_parameter("preview_width").value),
                int(self.get_parameter("preview_height").value),
            ),
            interpolation=cv2.INTER_AREA,
        )
        throttled = Image()
        throttled.header = message.header
        throttled.height = int(preview.shape[0])
        throttled.width = int(preview.shape[1])
        throttled.encoding = message.encoding
        throttled.is_bigendian = message.is_bigendian
        throttled.step = int(preview.shape[1] * preview.shape[2])
        throttled.data = preview.tobytes()
        self.image_publishers[topic].publish(throttled)
        OUTPUT.write_text(
            json.dumps(
                {
                    "minimum_period_s": minimum,
                    "preview_size": [throttled.width, throttled.height],
                    "counts": self.counts,
                    "last_stamp_s": self.last,
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )


def main():
    rclpy.init()
    node = Throttle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
