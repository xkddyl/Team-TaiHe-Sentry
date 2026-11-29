from types import SimpleNamespace

from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

from sentry_fusion.tf_timestamp_bridge import (
    clock_epoch_changed,
    prepare_timestamped_tf_message,
    stamp_ns,
    stamp_within_skew,
)


def test_stamp_helpers_preserve_nanoseconds():
    stamp = SimpleNamespace(sec=12, nanosec=345)
    assert stamp_ns(stamp) == 12_000_000_345
    assert stamp_within_skew(stamp, 12_100_000_000, 0.2)
    assert not stamp_within_skew(stamp, 13_000_000_000, 0.2)
    assert stamp_within_skew(
        SimpleNamespace(sec=0, nanosec=0),
        13_000_000_000,
        0.2,
    )


def _transform(parent, child, sec, nanosec):
    message = TransformStamped()
    message.header = Header(frame_id=parent)
    message.header.stamp.sec = sec
    message.header.stamp.nanosec = nanosec
    message.child_frame_id = child
    return message


def test_prepare_tf_preserves_measurement_stamp_and_fills_only_missing():
    original = TFMessage(
        transforms=[
            _transform("odom", "base_link", 10, 250_000_001),
            _transform("base_link", "mid360_link", 0, 0),
        ]
    )
    output, status = prepare_timestamped_tf_message(
        original,
        clock_ns=10_260_000_000,
        maximum_skew_s=0.5,
    )
    assert status["status"] == "ACCEPTED"
    assert status["missing_input_stamp_indices"] == [1]
    assert stamp_ns(output.transforms[0].header.stamp) == 10_250_000_001
    assert stamp_ns(output.transforms[1].header.stamp) == 10_260_000_000
    assert status["quality"] == "RESTAMPED_MISSING_AT_RECEIPT"


def test_prepare_tf_rejects_stale_transform_without_partial_output():
    message = TFMessage(
        transforms=[
            _transform("odom", "base_link", 9, 0),
            _transform("base_link", "mid360_link", 10, 900_000_000),
        ]
    )
    _output, status = prepare_timestamped_tf_message(
        message,
        clock_ns=11_000_000_000,
        maximum_skew_s=0.5,
    )
    assert status["status"] == "REJECTED_CLOCK_SKEW"
    assert status["stale_input_stamp_indices"] == [0]


def test_clock_epoch_rollback_uses_configured_threshold():
    assert clock_epoch_changed(10_000_000_000, 9_400_000_000, 0.5)
    assert not clock_epoch_changed(10_000_000_000, 9_800_000_000, 0.5)
    assert not clock_epoch_changed(0, 1_000_000_000, 0.5)
