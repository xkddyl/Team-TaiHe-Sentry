# Development History

## V013

Established the sensor scene, 11-link/10-DOF robot, standard ROS 2 TF,
camera/LiDAR/IMU streams, colored LiDAR points, RViz2 display, rosbag2 record
and replay. Hardware variant and real calibration remained unresolved.

## V014

Added the persistent four-swerve control runtime, 10-joint feedback,
wheel-derived odometry, timeout braking, emergency stop, synchronized RViz
RobotModel, and a ten-minute control soak.

## V014-3V3

Integrated the official RMUL 2027 3V3 field, validated field collisions and
multi-direction motion, and added initial simulated intrinsic/extrinsic
calibration and dynamic projection.

## V014.1

Raised the planar command limit to 0.5 m/s, tuned wheel speed limits and slip
compensation, added global steering alignment, increased RTX ray density, and
completed bounded bag/replay performance work. Wall-clock camera and fusion
rates remained below target.

## V014.2

Added native OpenCalib board import, simulated camera intrinsics, independent
LiDAR-camera extrinsics, complete four-swerve acceptance, first-person fusion,
and acceptance videos. Hardware calibration stayed blocked.

## V015

Introduced the explicitly frame-level LiDAR-ICP + IMU/wheel SLAM baseline,
pose graph, loop closure, 3D map, 2D occupancy, save/reload, and evaluation.

## V015.1

Added headless-first modes, full LiDAR-camera projection products, sparse
depth, colored cloud, lightweight camera monitor, background video, and
performance comparison. Mapping/fusion resource use was separated.

## V015.2

Added stricter temporal work, historical pose graph optimization, physical
occlusion tests, expanded maps, restart regressions, cleanup, and portable
same-path migration. Technical gates still failed or were blocked.

## V015.3

Diagnosed the occupancy-history rebuild defect; corrected occlusion pixel
orientation; saved pose before/after results against independent synchronized
Ground Truth; performed LiDAR scan A/B; completed a 38.34 m real PhysX route,
camera monitor close validation, 600 s motion soak, formal-map overwrite
protection, source CAD discovery, and different-path backup migration.

The final classification is Development Handoff / Pre-release / Partial
Acceptance. It is not a stable release.
