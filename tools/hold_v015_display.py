#!/usr/bin/env python3
"""Hold the display gimbal at the measured best view with zero chassis command."""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64


class DisplayHold(Node):
    def __init__(self):
        super().__init__(
            "v015_display_hold",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.twist = self.create_publisher(Twist, "/sentry/cmd_vel", 10)
        self.yaw = self.create_publisher(
            Float64, "/sentry/gimbal_yaw_cmd", 10
        )
        self.pitch = self.create_publisher(
            Float64, "/sentry/gimbal_pitch_cmd", 10
        )
        self.create_timer(0.2, self.publish_zero)
        self.create_timer(0.5, self.publish_gimbal)
        self.publish_gimbal()

    def publish_zero(self):
        self.twist.publish(Twist())

    def publish_gimbal(self):
        self.yaw.publish(Float64(data=-1.4))
        self.pitch.publish(Float64(data=0.14))


def main():
    rclpy.init()
    node = DisplayHold()
    try:
        rclpy.spin(node)
    finally:
        node.publish_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
