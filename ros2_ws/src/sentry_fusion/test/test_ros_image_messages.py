import numpy as np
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
