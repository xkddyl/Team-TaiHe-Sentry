# Decision Log

## D001 - Keep Ground Truth isolated

Ground Truth is evaluation-only. It is not used in SLAM prediction, mapping,
loop closure, or pose-graph constraints. This avoids self-confirming metrics.

## D002 - Use frame-level LiDAR ICP

The RTX MID-360S has no trustworthy per-point time. A frame-level
LiDAR-ICP/IMU/wheel baseline is therefore used instead of claiming Point-LIO
or point-wise deskew.

## D003 - Use SE(2) pose graph

The accepted route is planar. SE(2) with SciPy `least_squares` and `soft_l1`
is retained as a transparent baseline. It must not be described as full
six-DOF factor-graph SLAM.

## D004 - Use log-odds ray occupancy

Only actual sensor rays update FREE/OCCUPIED cells. Unknown remains unknown;
CAD and Ground Truth never fill the occupancy map.

## D005 - Use headless modes

HEADLESS_MAPPING disables camera/fusion. HEADLESS_FUSION preserves actual RTX
camera and LiDAR. GUI and RViz are inspection-only clients.

## D006 - Strict dual-time TF

Projection composes camera at image time with LiDAR at cloud time through the
continuous odom frame. Strict mode rejects approximate stale fallback.

## D007 - Preserve map history

Only mapping-mode shutdown saves the formal map. A small-session save cannot
overwrite a larger historical keyframe map.

## D008 - No unauthorized remote assets

Robot assets use the existing reviewed private asset repository. The official
RMUL2027 field is downloaded from its public release and is not re-uploaded.
Hardware documents and assets without redistribution authorization remain
local-only and are listed as restrictions.

## D009 - Use measurement-time LiDAR origin

Occupancy rays start at the LiDAR origin transformed from `base_link` at the
LiDAR measurement timestamp. Missing historical origins are not replaced with
the current mechanical pose or the chassis translation.

## D010 - Reject untrusted prediction time

SLAM prediction uses bounded interpolation over stamped odometry and IMU
history. If no sample supports the LiDAR timestamp within the configured gap,
the frame is rejected instead of using an arbitrary latest pose.

## D011 - Preserve TF stamps

The TF bridge may fill a missing stamp at receipt time, but it preserves every
nonzero input stamp and rejects mixed-time messages outside the configured
clock-skew bound. Receipt-time filling is not measurement-time synchronization.

## D012 - Require ICP observability evidence

ICP acceptance requires minimum correspondence support, minimum inlier ratio
and a covariance condition ratio. Low RMSE alone is not proof of a correct
global pose; repeated-structure validation remains a separate human-reviewed
experiment.

## D013 - Protect formal maps by policy and transaction

Formal map paths are non-writable by default. Candidate maps use complete
directory staging, a full-file manifest, directory-swap promotion and rollback.
Legacy object-array scans require an explicit controlled migration on a copy.

## D014 - Make safety per-sample

Route safety is checked while samples advance, not only after a phase. A
fault decision commands zero motion and aborts the route. Long motion remains
blocked until the state machine and stop evidence receive human review.

## D015 - Make every experiment immutable

New runs use a unique run ID and write source/config/evaluation hashes,
parameter snapshots and an immutable result below that run directory. Root
`latest.json` is only a pointer.

## D016 - Do not close R1 without an explicit base->SLAM frame

R2 treats the physical base-frame vertical axis and SLAM planar pose as
separate coordinate contracts. Until human review confirms the fixed rotation,
occupancy geometry and historical reconstruction remain blocked.

## D017 - Use atomic directory exchange

Map candidate promotion uses Linux `renameat2(RENAME_EXCHANGE)` on a
same-filesystem staging directory. This removes the old two-rename window in
which neither the old nor the new complete map existed.

## D018 - Watchdog must not wait for fresh sensor data

Safety silence detection uses a wall-clock watchdog outside the per-sample
callback. A stopped trajectory stream can therefore command zero motion and
abort without a subsequent normal trajectory message.

## D019 - Stop evidence is multi-source

Stop PASS requires four wheel target and actual values, current control status,
Ground Truth speed, PhysX speed and bounded timestamp age. A stale or missing
source is a failure, not an unknown-to-PASS conversion.

## D020 - Reference projects are architectural evidence only

BIT and PolarBear are Apache-2.0 architecture references. WMJ is GPL-3.0 and
its public Git repository contains no implementation source. No third-party
code or assets are copied without a separate license and compatibility review.

## D021 - Dependency layers are explicit

System apt packages, ROS packages, Python packages, workspace build products
and Isaac Sim are separate layers with separate manifests and checks.

## D022 - Asset mismatch blocks recovery

Missing assets, unexpected sizes or SHA-256 mismatches return non-zero and stop
the recovery/bootstrap path. A warning is not sufficient.

## D023 - Human review is a release gate

Unsigned review tables and `PENDING_HUMAN_REVIEW` markers block release mode.
Development checkpoints may be recorded only with an explicit development flag.
