from pathlib import Path
import cv2
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from sentry_fusion.fusion_node import image_bgr
p=Path('runs/usd_session_20261206/sensors/project_observation_01/image.first.cdr')
m=deserialize_message(p.read_bytes(),Image)
print(m.encoding,m.width,m.height,m.step)
print(cv2.imwrite(str(p.with_suffix('.png')),image_bgr(m)))
