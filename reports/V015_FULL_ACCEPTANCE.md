# V015 Full Acceptance

## Overall

`V015_FRAME_LEVEL_SLAM_KEY_GATES_PASS_WITH_DOCUMENTED_LIMITS`

## Gate summary

- `mapping_route`: **PASS**
- `high_speed_slam`: **PASS**
- `trajectory`: **PASS**
- `tf_audit`: **PASS**
- `map_save_load_relocalization`: **PASS**
- `loop_closure_geometric`: **PASS**
- `600s_soak`: **PASS**

## Mapping and localization

- Algorithm: `FRAME_LEVEL_LIDAR_ICP_WITH_IMU_WHEEL_PREDICTION`.
- ATE RMSE: `0.02901227972279997` m.
- ATE P95: `0.047091066791600474` m.
- Closure endpoint error: `0.062140307765824354` m.
- Map: `8089` points, `3` keyframes.
- Loop closure: `V015_LOOP_CLOSURE_PASS`.
- Saved-map relocalization: `V015_MAP_LOAD_RELOCALIZATION_PASS`.
- High-speed SLAM: `V015_0P5_MPS_SLAM_PASS`.
- Unit tests: `6 passed`.
- Final fused snapshot:
  `1092` visible
  points, projection ratio
  `0.11538461538461539`.

## Limits

The system is a frame-level ICP baseline, not a tightly coupled LIO. It does
not claim point-wise deskew, dynamic-Yaw SLAM, terrain traversal, or real
hardware calibration. See `BLOCKERS.md`.
