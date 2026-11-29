from collections import deque
from types import SimpleNamespace

import numpy as np

from sentry_fusion.fusion_node import (
    bounded_append,
    image_array,
    image_bgr,
    nearest_message,
    pack_rgb,
)


def stamp(value):
    return SimpleNamespace(
        sec=int(value), nanosec=int((value - int(value)) * 1e9)
    )


def test_nearest_message_respects_delta():
    messages = [
        SimpleNamespace(header=SimpleNamespace(stamp=stamp(1.0)), value="a"),
        SimpleNamespace(header=SimpleNamespace(stamp=stamp(1.1)), value="b"),
    ]
    item, delta = nearest_message(messages, 1.08, 0.12)
    assert item.value == "b"
    assert abs(delta - 0.02) < 1.0e-8
    item, delta = nearest_message(messages, 1.5, 0.12)
    assert item is None
    assert abs(delta - 0.4) < 1.0e-8


def test_image_array_rejects_unknown_encoding():
    message = SimpleNamespace(
        encoding="yuv422",
        data=b"",
        height=0,
        width=0,
    )
    try:
        image_array(message)
    except ValueError as exc:
        assert "unsupported" in str(exc)
    else:
        raise AssertionError("unknown encodings must be rejected explicitly")


def test_image_array_honors_row_padding():
    packed = np.asarray(
        [[[1, 2, 3], [4, 5, 6]]],
        dtype=np.uint8,
    )
    padded = np.zeros((1, 8), dtype=np.uint8)
    padded[0, :6] = packed.reshape(-1)
    message = SimpleNamespace(
        encoding="bgr8",
        data=padded.tobytes(),
        height=1,
        width=2,
        step=8,
    )
    np.testing.assert_array_equal(image_array(message), packed)


def test_image_array_supports_mono8_and_rejects_short_data():
    mono = SimpleNamespace(
        encoding="mono8",
        data=np.asarray([[1, 2]], dtype=np.uint8).tobytes(),
        height=1,
        width=2,
        step=2,
    )
    np.testing.assert_array_equal(
        image_array(mono), np.asarray([[1, 2]], dtype=np.uint8)
    )
    short = SimpleNamespace(
        encoding="rgb8",
        data=b"\x00" * 5,
        height=1,
        width=2,
        step=6,
    )
    try:
        image_array(short)
    except ValueError as exc:
        assert "expected at least" in str(exc)
    else:
        raise AssertionError("short image data must be rejected")


def test_image_bgr_normalizes_mono_rgb_rgba_and_bgra():
    mono = SimpleNamespace(
        encoding="mono8",
        data=np.asarray([[7, 9]], dtype=np.uint8).tobytes(),
        height=1,
        width=2,
        step=2,
    )
    np.testing.assert_array_equal(
        image_bgr(mono), np.asarray([[[7, 7, 7], [9, 9, 9]]])
    )
    rgb = SimpleNamespace(
        encoding="rgb8",
        data=np.asarray([[[1, 2, 3]]], dtype=np.uint8).tobytes(),
        height=1,
        width=1,
        step=3,
    )
    np.testing.assert_array_equal(image_bgr(rgb), [[[3, 2, 1]]])
    bgra = SimpleNamespace(
        encoding="bgra8",
        data=np.asarray([[[1, 2, 3, 4]]], dtype=np.uint8).tobytes(),
        height=1,
        width=1,
        step=4,
    )
    np.testing.assert_array_equal(image_bgr(bgra), [[[1, 2, 3]]])


def test_pack_rgb():
    packed = pack_rgb(np.asarray([[1, 2, 3]], dtype=np.uint8))
    assert packed.view(np.uint32).tolist() == [0x010203]


def test_bounded_append_reports_every_eviction():
    queue = deque(maxlen=2)
    assert not bounded_append(queue, "a")
    assert not bounded_append(queue, "b")
    assert bounded_append(queue, "c")
    assert list(queue) == ["b", "c"]
