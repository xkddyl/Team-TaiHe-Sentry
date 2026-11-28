# V015.4 Task Queue

| ID | Priority | Status | Task | Evidence |
|---|---|---|---|---|
| V4-01 | P0 | REMOTE_CLEAN_RECOVERY_PASS | GitHub 灾难恢复最终验收 | `REMOTE_RECOVERY_RESULT.json` |
| V4-02 | P0 | PASS | 冻结 handoff.3 | `HANDOFF3_RELEASE_STATUS.json` |
| V4-03 | P0 | PASS_WITH_LIMITS | 底盘超时停车机制 | `runs/timeout_stop/REPEATABILITY.json` |
| V4-04 | P0 | FAIL | SLAM 积压与实时性 | `runs/slam_realtime/RESULT.json` |
| V4-05 | P1 | PASS_WITH_LIMITS | MID-360 代理与观测 | `runs/lidar_observability/RESULT.json` |
| V4-06 | P0 | FAIL | 概率占据地图 | `runs/occupancy_reconstruction/RESULT.json` |
| V4-07 | P0 | FAIL | 30–60 m 多区域建图 | `runs/multi_region_mapping/RESULT.json` |
| V4-08 | P1 | FAIL | 位姿图效率与 ATE | `runs/pose_graph/RESULT.json` |
| V4-09 | P1 | FAIL | 相机 Writer 与吞吐 | `runs/camera_performance/v015_4_full_fusion.json` |
| V4-10 | P1 | FAIL | 独立遮挡与动态投影 | `runs/occlusion_independent/` |
| V4-11 | P1 | PASS_WITH_LIMITS | RViz 与严格 TF | `runs/rviz_dynamic/RESULT.json` |
| V4-12 | P0 | FAIL | 综合回归与交付 | `STATUS.json` |

No task is assigned to a person.
