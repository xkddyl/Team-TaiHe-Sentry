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

## V015.4

Completed a development audit of the V015.3-derived SLAM/Fusion stack. The
recorded feature round measured 38.34 m real motion, but retained FAIL gates
for ATE, full-field occupancy coverage, timestamp matching, camera throughput,
independent occlusion generalization and dynamic pixel truth. The audit found
additional source-level defects in ray origin semantics, parameter defaults,
time prediction, TF stamp rewriting, image row padding, map persistence and
safety checks.

## V015.4-R1

Created `fix/v015.4-core-audit` from the frozen V015.4 commit `28111f4`.
Implemented correction and offline verification for AUDIT-C01 through C13:
measurement-time LiDAR origins, parameter contracts, bounded timestamp
interpolation, explicit preprocessing semantics, ICP observability checks,
same-input occupancy comparisons, TF stamp preservation, bounded fusion
queues, `Image.step`, per-sample safety decisions, measured stop confirmation,
formal-map write protection, safe keyframe scan migration and unique run
provenance.

The round produced 40 passing pure-logic tests, a successful two-package ROS
build, a 53-parameter live ROS snapshot and a byte-for-byte formal-map hash
census. Historical origins remain unavailable for all 152 keyframes. No new
long-distance motion or full Isaac simulation was performed. Overall status is
`V015_4_R1_CORE_REMEDIATION_PARTIAL_ACCEPTANCE`; human safety and mathematical
review remains pending.

## V015.4-R2

Created `fix/v015.4-r2-validation` from R1 commit `7c8c33a`. Re-reviewed all
AUDIT-C01-C13 changes instead of inheriting R1 status. Added actual ROS
Odometry, IMU, TF, PointCloud2 and Image message tests; expanded the parameter
contract to every static source default; tightened the known-transform ICP
tolerance; added planar-normal ICP rejection; corrected mono/RGBA/BGRA image
consumption; added a wall-clock safety watchdog and strict GT/PhysX/control
status stop evidence; replaced two-step map directory replacement with
`renameat2(RENAME_EXCHANGE)`; and repeated deterministic the original-vs-R1
occupancy comparison.

The independent coordinate audit found a remaining blocking issue: physical
`base_link` is approximately local `-Y` up, while SLAM consumes base-frame
points through a Z-up X-Y planar pose without an explicit base->SLAM rotation.
Historical acquisition evidence is also absent for all 152 formal keyframes.
The resulting status is
`V015_4_R2_VALIDATION_PARTIAL_COORDINATE_BLOCKED`, not a stable release.

## V016 Development Baseline

Restored the clean R2 remote checkpoint and created
`fix/v015.4-r3-remediation`. No unsubmitted R3 work was found. Audited the
BIT, PolarBear and WMJ reference repositories by exact commit/license and
completed the original-vs-reference architecture map.

Implemented R3/N22-N28 infrastructure: explicit nonfinite/time-gap safety
faults, fail-closed asset manifests, pinned auxiliary assets, dependency layer
checks and version locks, complete runtime parameter snapshots, a mandatory
human-review release gate, and the V016 module/interface contract.

The final classification is `PARTIAL_COMPLETION`. Coordinate review and
historical registration ambiguity remain blocking.

## 2026-12-05T17:41:29.987269+00:00 本地持续整改

继承e2597d7，代码7816a81db835fb408aa8a05c7f6c76a7833b5292，双包构建与165项安装测试通过；修复资产提升、输入校验、地图事务、状态判定、证据追溯和迁移保护。Isaac连接/全资产组合仍BLOCKED。无远端推送。
