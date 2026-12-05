from collections import deque
from types import SimpleNamespace

import numpy as np
import pytest
from sensor_msgs.msg import Image

from sentry_fusion.fusion_node import image_array, image_bgr


def test_ros_image_message_row_padding_and_bgra_normalization():
    padded = np.zeros((2, 10), dtype=np.uint8)
    padded[0, :8] = [1, 2, 3, 4, 5, 6, 7, 8]
    padded[1, :8] = [9, 10, 11, 12, 13, 14, 15, 16]
    message = Image()
    message.height = 2
    message.width = 2
    message.encoding = "bgra8"
    message.step = 10
    message.data = padded.tobytes()
    native = image_array(message)
    assert native.shape == (2, 2, 4)
    bgr = image_bgr(message)
    np.testing.assert_array_equal(
        bgr,
        np.asarray(
            [
                [[1, 2, 3], [5, 6, 7]],
                [[9, 10, 11], [13, 14, 15]],
            ],
            dtype=np.uint8,
        ),
    )


@pytest.mark.parametrize("width,height,step,data,error", [
    (1, 1, 0, b"\x01\x02\x03", "Image.step"),
    (1, 1, 3, b"\x01\x02\x03\x04", "Image data"),
    (0, 1, 0, b"", "dimensions"),
    (1, 0, 3, b"", "dimensions"),
])
def test_ros_image_rejects_invalid_layout(width, height, step, data, error):
    message = Image(width=width, height=height, encoding="bgr8", step=step, data=data)
    with pytest.raises(ValueError, match=error):
        image_array(message)


@pytest.mark.parametrize("encoding,step,data", [
    ("yuv422", 3, b"\x00" * 3),
    ("rgb8", 3, b"\x00" * 2),
    ("rgb8", 0, b"\x00" * 3),
])
def test_image_callback_rejects_bad_frame_and_accepts_next(encoding, step, data):
    from sentry_fusion.fusion_node import SentryFusionNode

    statuses = []
    processed = []
    node = SimpleNamespace(
        images=deque(maxlen=2), stats={"image_queue_dropped": 0},
        publish_status=statuses.append,
        try_process_queued_cloud=lambda: processed.append(True),
    )
    bad = Image(width=1, height=1, encoding=encoding, step=step, data=data)
    SentryFusionNode.on_image(node, bad)
    assert not node.images
    assert not processed
    assert node.stats["invalid_images_rejected"] == 1
    assert statuses[-1]["state"] == "INVALID_IMAGE_DROPPED"
    assert statuses[-1]["error"]
    good = Image(width=1, height=1, encoding="rgb8", step=4, data=b"\x01\x02\x03\xff")
    SentryFusionNode.on_image(node, good)
    assert list(node.images) == [good]
    assert processed == [True]
    np.testing.assert_array_equal(image_bgr(good), [[[3, 2, 1]]])
