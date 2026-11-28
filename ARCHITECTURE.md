# Architecture

The current system is an Isaac Sim + ROS 2 simulation stack.

- Sensor scene: robot, four swerve modules, yaw/pitch, camera, RTX LiDAR,
  IMU, and RMUL2027 3V3 field.
- Control: in-process PhysX articulation control with four-wheel alignment,
  rate limits, timeout braking, emergency stop, wheel odometry, and gimbal
  controls.
- Fusion: strict camera/LiDAR timestamps, odom-based double-time transform,
  calibrated projection, Z-buffer/silhouette visibility, sparse depth,
  colored cloud, and statistics.
- SLAM: frame-level LiDAR ICP, IMU/wheel prediction, keyframes, real scan loop
  candidates, SE(2) pose graph, 3D map, and ray/log-odds 2D occupancy.
- Runtime: headless-first modes, project-owned PID files, bounded stop, and
  formal-map overwrite protection.
