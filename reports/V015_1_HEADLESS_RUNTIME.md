# V015.1 Headless Runtime Acceptance

## Result

`V015_1_HEADLESS_RUNTIME_PASS`.

Isaac Sim 6.0.1 was launched without a GUI window. PhysX, ROS 2 Bridge,
simulation clock, JointState, wheel odometry, TF, RTX LiDAR, IMU, and SLAM were
active. The active stage had one PhysicsScene, 480 Hz physics, Z-up units in
meters, and a running timeline.

## Mapping mode

`HEADLESS_MAPPING` disables only the industrial camera Prim, its ROS graph, and
its render product. The LiDAR, IMU, physics, control, TF, and SLAM remain
active. The mapping route passed without requiring the disabled camera Topic.

## Fusion mode

`HEADLESS_FUSION` retains the real industrial-camera Prim, ROS camera helper,
RenderProduct, and RTX LiDAR RenderProduct. It published:

- `/sentry/camera/image_raw`
- `/sentry/camera/camera_info`
- `/sentry/lidar/points`
- `/sentry/imu`
- `/sentry/joint_states`
- `/sentry/fusion/lidar_projection/image`
- `/sentry/fusion/projection_only/image`
- `/sentry/fusion/sparse_depth/image`
- `/sentry/fusion/sparse_depth/mask`
- `/sentry/fusion/colored_points`
- `/sentry/fusion/camera_visible_points`
- `/sentry/fusion/lidar_projection/stats`

Runtime inspection found the camera and LiDAR sensor prims, live physics, and
render products. No camera substitute or synthetic scan source was used.

## Recovery finding

On a new Play epoch, the SLAM preprocessor previously recreated its TF buffer
and lost the cached static sensor chain. The fix replays known `tf_static`
transforms after resetting dynamic samples. Post-fix preprocessing and SLAM
recovered, and `/sentry/slam/odom` resumed.

Evidence: `runs/headless_validation/RESULT.json`,
`runs/headless_validation/OPEN_RESULT.json`, and
`runs/headless_validation/RUNTIME_INSPECTION.json`.
