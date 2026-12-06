"""Late-join occupancy grid and service consistency check."""
import collections
import hashlib
import json
import time
import rclpy
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetMap
from rclpy.qos import QoSProfile, DurabilityPolicy

rclpy.init()
node = rclpy.create_node("pb_map_reader")
messages = []
start = time.monotonic()
subscription = node.create_subscription(OccupancyGrid, "/map", messages.append,
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
client = node.create_client(GetMap, "/pb_static_map/map")
assert client.wait_for_service(timeout_sec=8)
future = client.call_async(GetMap.Request())
while time.monotonic() - start < 12 and (not messages or not future.done()):
    rclpy.spin_once(node, timeout_sec=.1)
print("elapsed_s", time.monotonic() - start, "topic_count", len(messages), flush=True)
assert messages and future.done()
topic = messages[0]
service = future.result().map
assert topic == service
print(json.dumps(dict(frame=topic.header.frame_id, resolution=topic.info.resolution,
    origin=str(topic.info.origin), width=topic.info.width, height=topic.info.height,
    histogram=dict(collections.Counter(topic.data)), sha256=hashlib.sha256(topic.data.tobytes()).hexdigest())))
node.destroy_node()
rclpy.shutdown()
