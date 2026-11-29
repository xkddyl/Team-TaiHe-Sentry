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
