"""Restamp Isaac dynamic transform values with the unified simulation clock."""

from __future__ import annotations

import copy
import json
import math
from collections import deque
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def stamp_within_skew(stamp, clock, maximum_skew_s):
    value = stamp_ns(stamp)
    return value <= 0 or abs(value - int(clock)) <= int(
        float(maximum_skew_s) * 1_000_000_000
    )


def clock_epoch_changed(previous_ns, current_ns, rollback_threshold_s=0.5):
    return (
        int(previous_ns) > 0
        and int(current_ns)
        + int(float(rollback_threshold_s) * 1_000_000_000)
        < int(previous_ns)
    )


def prepare_timestamped_tf_message(message, clock_ns, maximum_skew_s):
    """Fill only missing TF stamps and reject stale mixed-time messages."""
    output = copy.deepcopy(message)
    missing = []
    stale = []
    for index, transform in enumerate(output.transforms):
        original_ns = stamp_ns(transform.header.stamp)
        if original_ns <= 0:
            missing.append(index)
            stamp_sec, stamp_nanosec = divmod(
                int(clock_ns), 1_000_000_000
            )
            transform.header.stamp.sec = stamp_sec
            transform.header.stamp.nanosec = stamp_nanosec
        elif not stamp_within_skew(
            transform.header.stamp,
            clock_ns,
            maximum_skew_s,
        ):
            stale.append(index)
    return output, {
        "status": "REJECTED_CLOCK_SKEW" if stale else "ACCEPTED",
        "missing_input_stamp_indices": missing,
        "stale_input_stamp_indices": stale,
        "quality": (
            "RESTAMPED_MISSING_AT_RECEIPT"
            if missing
            else "PRESERVED_INPUT_STAMP"
        ),
    }


class TfTimestampBridge(Node):
    def __init__(self):
        super().__init__("sentry_tf_timestamp_bridge")
        self.declare_parameter("input_topic", "/tf_isaac_raw")
        self.declare_parameter("output_topic", "/tf")
        self.declare_parameter("drop_world_base_from_tf", True)
        self.declare_parameter(
            "ground_truth_tf_topic", "/tf_ground_truth"
        )
        self.declare_parameter("timestamp_policy", "restamp_missing_only")
        self.declare_parameter("max_clock_skew_s", 0.5)
        self.declare_parameter(
            "audit_path", "runtime/tf_timestamp_audit.jsonl"
        )
        self.declare_parameter(
            "time_quality_topic",
            "/sentry/ground_truth/time_quality",
        )
        self.declare_parameter("audit_max_records", 1000)
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
        )
        output_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
        )
        self.latest_clock = None
        self.forwarded = 0
        self.rejected_no_clock = 0
        self.stats = {"rejected_clock_skew_messages": 0}
        self.last_clock_epoch_ns = 0
        self.last_odom = None
        self.odom_pose_history = deque(maxlen=40)
        self.velocity_window_s = 0.10
        self.publisher = self.create_publisher(
            TFMessage, self.get_parameter("output_topic").value, output_qos
        )
        self.odometry_publisher = self.create_publisher(
            Odometry, "/sentry/ground_truth/odom", output_qos
        )
        self.ground_truth_tf_publisher = self.create_publisher(
            TFMessage,
            self.get_parameter("ground_truth_tf_topic").value,
            output_qos,
        )
        self.time_quality_publisher = self.create_publisher(
            String,
            self.get_parameter("time_quality_topic").value,
            output_qos,
        )
        self.create_subscription(
            Clock, "/clock", self.on_clock, qos
        )
        self.create_subscription(
            TFMessage,
            self.get_parameter("input_topic").value,
            self.on_tf,
            qos,
        )
        self.audit_path = Path(
            self.get_parameter("audit_path").value
        )
        if str(self.get_parameter("timestamp_policy").value) != (
            "restamp_missing_only"
        ):
            raise ValueError(
                "unsupported timestamp_policy; only "
                "restamp_missing_only is allowed"
            )
        self.audit_path.parent.mkdir(parents=True, exist_ok=True)
        self.audit_written = 0

    def on_clock(self, message):
        self.latest_clock = message.clock

    def on_tf(self, message):
        if self.latest_clock is None:
            self.rejected_no_clock += 1
            return
        clock_ns = (
            int(self.latest_clock.sec) * 1_000_000_000
            + int(self.latest_clock.nanosec)
        )
        if clock_epoch_changed(self.last_clock_epoch_ns, clock_ns):
            self.last_odom = None
            self.odom_pose_history.clear()
        self.last_clock_epoch_ns = clock_ns
        raw_output, timestamp_status = prepare_timestamped_tf_message(
            message,
            clock_ns,
            float(self.get_parameter("max_clock_skew_s").value),
        )
        missing_count = len(
            timestamp_status["missing_input_stamp_indices"]
        )
        if timestamp_status["status"] != "ACCEPTED":
            self.stats["rejected_clock_skew_messages"] += 1
            return
        output = copy.deepcopy(raw_output)
        ground_truth_only = None
        if bool(self.get_parameter("drop_world_base_from_tf").value):
            ground_truth_only = copy.deepcopy(output)
            output.transforms = [
                transform
                for transform in output.transforms
                if not (
                    transform.header.frame_id == "world"
                    and transform.child_frame_id == "base_link"
                )
            ]
            ground_truth_only.transforms = [
                transform
                for transform in ground_truth_only.transforms
                if (
                    transform.header.frame_id == "world"
                    and transform.child_frame_id == "base_link"
                )
            ]
        if output.transforms:
            self.publisher.publish(output)
        if ground_truth_only is not None and ground_truth_only.transforms:
            self.ground_truth_tf_publisher.publish(ground_truth_only)
            self.time_quality_publisher.publish(
                String(
                    data=json.dumps(
                        {
                            "quality": (
                                timestamp_status["quality"]
                            ),
                            "input_stamp_missing_count": missing_count,
                            "input_stamp_stale_count": len(
                                timestamp_status[
                                    "stale_input_stamp_indices"
                                ]
                            ),
                            "clock_ns": clock_ns,
                        },
                        separators=(",", ":"),
                    )
                )
            )
        self.publish_ground_truth(raw_output)
        self.audit_timestamps(
            message,
            raw_output,
            clock_ns,
            (
                "RESTAMPED_MISSING_INPUT_STAMP"
                if missing_count
                else "PRESERVED_INPUT_STAMP"
            ),
        )
        self.forwarded += 1

    def publish_ground_truth(self, message):
        body = next(
            (
                item
                for item in message.transforms
                if item.header.frame_id == "world"
                and item.child_frame_id == "base_link"
            ),
            None,
        )
        if body is None:
            return
        stamp = body.header.stamp
        timestamp = float(stamp.sec) + float(stamp.nanosec) * 1.0e-9
        position = body.transform.translation
        rotation = body.transform.rotation
        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = "world"
        odometry.child_frame_id = "base_link"
        odometry.pose.pose.position.x = float(position.x)
        odometry.pose.pose.position.y = float(position.y)
        odometry.pose.pose.position.z = float(position.z)
        odometry.pose.pose.orientation.x = float(rotation.x)
        odometry.pose.pose.orientation.y = float(rotation.y)
        odometry.pose.pose.orientation.z = float(rotation.z)
        odometry.pose.pose.orientation.w = float(rotation.w)
        yaw = math.atan2(
            2.0
            * (
                float(rotation.w) * float(rotation.z)
                + float(rotation.x) * float(rotation.y)
            ),
            1.0
            - 2.0
            * (
                float(rotation.y) * float(rotation.y)
                + float(rotation.z) * float(rotation.z)
            ),
        )
        self.odom_pose_history.append(
            (
                timestamp,
                (
                    float(position.x),
                    float(position.y),
                    float(position.z),
                ),
                yaw,
            )
        )
        while (
            len(self.odom_pose_history) > 3
            and timestamp
            - self.odom_pose_history[1][0]
            > self.velocity_window_s * 1.5
        ):
            self.odom_pose_history.popleft()
        reference = (
            self.odom_pose_history[0]
            if len(self.odom_pose_history) > 1
            else None
        )
        if reference is not None:
            previous_time, previous_position, previous_yaw = reference
            delta_time = timestamp - previous_time
            if delta_time >= self.velocity_window_s * 0.5:
                odometry.twist.twist.linear.x = (
                    float(position.x) - previous_position[0]
                ) / delta_time
                odometry.twist.twist.linear.y = (
                    float(position.y) - previous_position[1]
                ) / delta_time
                odometry.twist.twist.linear.z = (
                    float(position.z) - previous_position[2]
                ) / delta_time
                yaw_delta = math.atan2(
                    math.sin(yaw - previous_yaw),
                    math.cos(yaw - previous_yaw),
                )
                odometry.twist.twist.angular.z = yaw_delta / delta_time
                for index in range(6):
                    odometry.twist.covariance[index * 6 + index] = 0.002
        self.last_odom = self.odom_pose_history[-1]
        self.odometry_publisher.publish(odometry)

    def audit_timestamps(self, original, output, clock_ns, policy):
        limit = int(self.get_parameter("audit_max_records").value)
        if self.audit_written >= limit:
            return
        with self.audit_path.open("a", encoding="utf-8") as stream:
            for source, emitted in zip(
                original.transforms, output.transforms
            ):
                if self.audit_written >= limit:
                    break
                original_ns = (
                    int(source.header.stamp.sec) * 1_000_000_000
                    + int(source.header.stamp.nanosec)
                )
                output_ns = (
                    int(emitted.header.stamp.sec) * 1_000_000_000
                    + int(emitted.header.stamp.nanosec)
                )
                stream.write(
                    json.dumps(
                        {
                            "parent": emitted.header.frame_id,
                            "child": emitted.child_frame_id,
                            "clock_ns": clock_ns,
                            "input_stamp_ns": original_ns,
                            "output_stamp_ns": output_ns,
                            "policy": policy,
                        },
                        separators=(",", ":"),
                    )
                    + "\n"
                )
                self.audit_written += 1


def main(args=None):
    rclpy.init(args=args)
    node = TfTimestampBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
