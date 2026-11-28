# V014-3V3 rosbag2 replay validation

The projection bag
`bags/v014_3v3_projection_20261126_193204` was replayed at 2x in the isolated
ROS domain 58. This prevents its `/clock` from conflicting with the live
simulation on domain 57.

The player exited normally with code 0. An rclpy subscriber checked message
contents, not only `ros2 bag info`.

| Topic | Replayed samples |
| --- | ---: |
| `/clock` | 1350 |
| `/sentry/camera/image_raw` | 95 |
| `/sentry/camera/camera_info` | 169 |
| `/sentry/lidar/points` | 169 |
| `/sentry/imu` | 1351 |
| `/sentry/fusion/colored_points` | 114 |
| `/sentry/fusion/lidar_projection/image` | 56 |
| `/sentry/fusion/lidar_projection/stats` | 114 |
| `/sentry/joint_states` | 1003 |
| `/sentry/odom` | 1003 |
| `/sentry/control_status` | 1003 |
| `/sentry/ground_truth/odom` | 1340 |
| `/tf` | 1340 |
| `/tf_static` | 5 |

Subscriber checks passed for RGB image bytes, CameraInfo, non-empty LiDAR,
finite IMU, exactly 10 joint names/positions, odometry, non-black RGB in the
colored cloud, projection image bytes, parsed projection statistics, dynamic
TF, static TF and clock.

Status: `V014_3V3_BAG_REPLAY_SUBSCRIBER_PASS`.

Evidence:

- `runs/v014_3v3_bag_replay/RESULT.json`
- `runs/v014_3v3_bag_replay/bag_play.log`
