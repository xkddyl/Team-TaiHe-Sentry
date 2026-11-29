import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

from sentry_slam.preprocess import PreprocessNode, make_cloud


@pytest.fixture
def preprocess_node():
    rclpy.init()
    node = PreprocessNode()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_preprocess_ros_message_applies_explicit_ground_axis(preprocess_node):
    transform = TransformStamped()
    transform.header.frame_id = "base_link"
    transform.child_frame_id = "mid360_link"
    transform.transform.rotation.w = 1.0
    preprocess_node.on_tf_static(TFMessage(transforms=[transform]))
    clock = Clock()
    clock.clock.sec = 10
    preprocess_node.on_clock(clock)
    points = np.asarray(
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [2.0, 0.0, 1.0]],
        dtype=np.float32,
    )
    cloud = make_cloud("mid360_link", cloud_stamp(), points)
    preprocess_node.on_cloud(cloud)
    assert preprocess_node.frames == 1
    assert preprocess_node.last_status["raw_count"] == 3
    assert preprocess_node.last_status["ground_removed_count"] == 1
    assert preprocess_node.last_status["ground_axis"].startswith("-Y")


def cloud_stamp():
    from builtin_interfaces.msg import Time

    return Time(sec=10, nanosec=0)
