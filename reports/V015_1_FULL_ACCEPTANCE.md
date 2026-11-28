# V015.1 Full Acceptance

## Overall

`V015_1_HEADLESS_FUSION_SLAM_ACCEPTED_WITH_DOCUMENTED_LIMITS`

## Gates

- `v015_baseline_preserved`: **PASS**
- `opencalib_native_import`: **PASS**
- `camera_intrinsics`: **PASS**
- `lidar_camera_extrinsics`: **PASS**
- `headless_mapping`: **PASS**
- `headless_fusion`: **PASS**
- `projection_module`: **PASS**
- `camera_monitor`: **PASS**
- `headless_fusion_video`: **PASS**
- `mapping_route`: **PASS**
- `slam_motion_matrix`: **PASS**
- `trajectory_evaluation`: **PASS**
- `loop_closure`: **PASS**
- `high_speed_slam`: **PASS**
- `map_load_relocalization`: **PASS**
- `tf_audit`: **PASS**
- `imu_audit`: **PASS**
- `600s_soak`: **PASS**
- `resource_audit`: **PASS**
- `runtime_ownership`: **PASS**
- `gui_inspection_evidence`: **PASS**

## Motion and localization

- Maximum planar command: `0.5 m/s`.
- Wheel feedback limit: `10.5 rad/s`; wheel radius `0.0525 m`.
- Current 0.5 m/s SLAM steady speed:
  `0.4875817779749371 m/s`.
- Current 0.5 m/s sampled peak speed:
  `1.0682037495294734 m/s`; P95 sample speed
  `0.5446144814788059 m/s`.
- Acceleration time to 0.45 m/s:
  `0.6166666660000004 s`; stop distance
  `0.3529195011106577 m`.
- Mapping route: `V015_MAPPING_ROUTE_PASS`.
- In-place/composite motion matrix: `V015_1_SLAM_MOTION_MATRIX_PASS`.
- ATE RMSE: `0.022858105141622797 m`.
- ATE P95: `0.03578519071849515 m`.
- Loop closure: `V015_LOOP_CLOSURE_PASS`, accepted
  `1` event.
- Relocalization: `V015_MAP_LOAD_RELOCALIZATION_PASS`.
- TF audit: `V015_TF_AUDIT_PASS`.

## Projection and video

- Headless fusion states: `15`.
- Maximum synced image/LiDAR delta:
  `0.10000000200000159 s`.
- Best dynamic-matrix coverage:
  `11.4241%`.
- Official fusion video: `V015_1_FUSION_VIDEO_PASS`.
- Real sensor frames: `81`.

## 600 s soak

`V015_600S_SOAK_PASS` over wall time
`600.0113418090041` s.

| Topic | Wall rate |
|---|---:|
| `clock` | `38.768` Hz |
| `imu` | `38.768` Hz |
| `camera_info` | `4.848` Hz |
| `lidar` | `4.780` Hz |
| `ground_truth` | `38.794` Hz |
| `tf` | `106.510` Hz |
| `slam_odom` | `4.787` Hz |
| `slam_status` | `4.787` Hz |
| `joint_state` | `29.049` Hz |
| `wheel_odom` | `29.048` Hz |
| `control_status` | `29.048` Hz |
| `camera` | `0.838` Hz |
| `colored_points` | `2.290` Hz |
| `depth_mask` | `2.288` Hz |
| `fusion_stats` | `2.288` Hz |
| `projection_image` | `1.768` Hz |
| `projection_only` | `1.313` Hz |
| `sparse_depth` | `1.220` Hz |

## Limits

The system uses a frame-level LiDAR/IMU/wheel baseline and an engineering RTX
LiDAR surrogate. It does not claim point-wise deskew, tight-coupled LIO,
5 Hz wall-clock fusion, dynamic pixel RMS without independent truth, hardware
calibration, global relocalization, or ramp/tunnel SLAM. See `BLOCKERS.md`.
