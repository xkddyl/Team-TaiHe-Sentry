from types import SimpleNamespace

import numpy as np

from sentry_fusion.fusion_node import (
    image_array,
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
        encoding="mono8",
        data=b"",
        height=0,
        width=0,
    )
    try:
        image_array(message)
    except ValueError as exc:
        assert "unsupported" in str(exc)
    else:
        raise AssertionError("mono8 must be rejected explicitly")


def test_pack_rgb():
    packed = pack_rgb(np.asarray([[1, 2, 3]], dtype=np.uint8))
    assert packed.view(np.uint32).tolist() == [0x010203]
