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
