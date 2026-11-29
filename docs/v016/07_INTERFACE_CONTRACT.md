# V016 Interface Contract

## Frames

- `map`: global estimator frame, owned by SLAM.
- `odom`: continuous local odometry frame, owned by motion runtime/SLAM.
- `base_link`: physical robot base frame. Its mechanical axis convention is
  `PENDING_HUMAN_REVIEW`; current R2 evidence indicates local `-Y` is up.
- `mid360_link`: LiDAR measurement frame.
- `yaw1_Link`, `pitch_Link`: mechanical gimbal frames.
- `camera_optical_frame`: optical frame with Z forward, X right, Y down.

## Critical topics

| Topic | Type | Producer | Consumer | Contract |
| --- | --- | --- | --- | --- |
| `/clock` | `rosgraph_msgs/Clock` | Isaac bridge | all simulation nodes | monotonic within Play epoch |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | Isaac bridge/SLAM | SLAM, Fusion, RViz | measurement stamp preserved; missing stamp marked |
| `/sentry/lidar/points` | `sensor_msgs/PointCloud2` | Isaac RTX | preprocess/fusion | frame `mid360_link`, frame-level timing |
| `/sentry/camera/image_raw` | `sensor_msgs/Image` | Isaac camera | Fusion | 1440x1080 source; row padding supported |
| `/sentry/camera/camera_info` | `sensor_msgs/CameraInfo` | Isaac camera | Fusion | K/D synchronized to image stamp |
| `/sentry/imu` | `sensor_msgs/Imu` | Isaac IMU | SLAM | frame `imu_link` |
| `/sentry/odom` | `nav_msgs/Odometry` | motion runtime | SLAM | wheel-derived planar pose |
| `/sentry/cmd_vel` | `geometry_msgs/Twist` | test/operator | motion runtime | bounded planar command |
| `/sentry/slam/odom` | `nav_msgs/Odometry` | SLAM | evaluation | map-frame estimate |
| `/map` | `nav_msgs/OccupancyGrid` | SLAM | RViz/evaluation | FREE=0, OCC=100, UNKNOWN=-1 |

## Time contract

- Preserve sensor measurement stamps.
- Record receipt-time filling separately from measurement time.
- Never extrapolate beyond configured interpolation gaps.
- Reject NaN/Inf observation values and simulation-time discontinuities.
- Keep wall time, simulation time, source rate, algorithm rate and video FPS
  in separate fields.

## Safety contract

- Any publisher/consumer disconnect, stale evidence, nonfinite value or
  unexpected epoch change requires zero command and abort.
- Stop PASS requires four wheel targets, four wheel actual rates, Ground Truth,
  PhysX speed and fresh timestamps.

## Persistence contract

- Formal maps and original assets are read-only by policy.
- Candidate map promotion uses complete manifest verification and atomic
  same-filesystem directory exchange.
- Historical evidence is never rewritten by a failed run.
