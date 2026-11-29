# Project Context

## Mission

Team TaiHe's RoboMaster 2027 autonomous sentry is developed in Isaac Sim 6.0.1
with ROS 2 Jazzy. The active line is the V016 infrastructure baseline on
`fix/v015.4-r3-remediation`, based on R2 commit `6429423`. V015.5 development
is paused and autonomous navigation/RL remain outside the approved scope.
The robot uses an 11-link and 10-active-DOF four-swerve chassis,
center yaw/pitch gimbal, industrial camera, RTX MID-360S engineering surrogate,
and MID-360S IMU.

## Architecture

- `ros2_ws/src/sentry_fusion`: camera/LiDAR synchronization, strict dual-time
  TF, projection, sparse depth, colored cloud, and visibility states.
- `ros2_ws/src/sentry_slam`: frame-level LiDAR ICP with IMU/wheel prediction,
  real scan-to-keyframe loop candidates, SE(2) pose graph, 3D map, and
  log-odds occupancy grid.
- `tools/v014_motion_runtime.py`: four-swerve and gimbal controls in the Isaac
  process.
- `tools/v015_3_manager.sh`: bounded mode and process ownership manager.
- `scenes/`: fusion, mapping, and OpenCalib scene layers.
- `config/`: sensor, swerve, calibration, TF, and runtime contracts.
- `maps/`: accepted 152-keyframe V015.3 map and pose graph.

The estimator does not consume simulation Ground Truth. RTX LiDAR is a rotary
surrogate and has no trustworthy per-point timestamps; no point-wise deskew is
claimed.

## Interfaces

Core inputs are `/sentry/cmd_vel`, `/sentry/camera/image_raw`,
`/sentry/camera/camera_info`, `/sentry/lidar/points`, `/sentry/imu`,
`/sentry/joint_states`, `/tf`, `/tf_static`, and `/clock`.

Core outputs are `/sentry/odom`, `/sentry/slam/odom`, `/map`,
`/sentry/fusion/lidar_projection/image`,
`/sentry/fusion/projection_only/image`,
`/sentry/fusion/sparse_depth/image`,
`/sentry/fusion/sparse_depth/mask`, `/sentry/fusion/colored_points`,
`/sentry/fusion/camera_visible_points`, and
`/sentry/fusion/lidar_projection/stats`.

## Current Limitations

Full-field coverage, timestamp matching, camera throughput, and timeout-stop
remain open. Dynamic pixel accuracy and real-hardware calibration are blocked.
All 152 historical formal keyframes lack a measurement-time sensor origin, so
exact historical occupancy reconstruction is blocked. Coordinate, SLAM timing,
TF/Ground Truth semantics, ICP degeneracy, occupancy semantics and control
safety remain under human review. See `BLOCKERS.md` and
`docs/audit/HUMAN_REVIEW_REQUIRED.md`. V016 module boundaries and migration
policy are in `docs/v016/`.
