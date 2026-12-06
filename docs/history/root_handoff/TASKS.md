# V015.4 Task Queue

## 导航专项当前检查点

主矩阵与消融已执行，失败保留；下一步是先冻结延迟补偿对照，再在同一通用CPU基准验证。运动学冻结，感知暂停。

见 `reports/NAVIGATION_STUDY_20261206_REPORT.md` 和 `runs/navigation_study_20261206/RESULT.json`。

## 2026-12-06 当前任务方向

无武装四舵轮PhysX基线与通用导航基线已PASS_WITH_LIMITS；下一步按project_memory/TASK_QUEUE.json开展预冻结的通用失配/约束研究。感知/相机/雷达/标定/历史SLAM性能暂停，原运动学保留。

报告：`reports/KINEMATICS_NAV_20261206_ENGINEERING_REPORT.md`。

## V016-R4 Foundation Contract

Canonical machine-readable queue:
`project_memory/TASK_QUEUE.json` and
`runs/v016_r4/20261130T003726_CST/R4_TRACEABILITY_MATRIX.json`.

- R4-01 is blocked pending mechanical review.
- R4-07 remains human-only.
- R4-06 is locally blocked by an asset-root-escaping symlink.
- R4-13 retains unresolved third-party license status.
- Other R4 development-side results retain the limits recorded in their
  `runs/v016_r4/20261130T003726_CST/R4-*_RESULT.json` receipts.

## V016 Development Baseline / R3 Remediation

| ID | Priority | Status | Task | Evidence |
|---|---|---|---|---|
| R3-01 | P0 | BLOCKED_PENDING_HUMAN_REVIEW | 坐标契约与机械轴 | `runs/v016_overnight/R3_CLOSURE_MATRIX.json` |
| R3-02 | P0 | PASS_WITH_LIMITS | 时间、epoch 与跨模块状态 | `ros2_ws/src/sentry_slam/test/test_ros_slam_messages.py` |
| R3-03 | P0 | PASS_WITH_LIMITS_OFFLINE_ONLY | 停车证据和安全故障处理 | `runs/v015_4_r2_validation/R2_ROS_FAULT_INJECTION.json` |
| R3-04 | P0 | PASS_WITH_LIMITS | 地图事务与完整性 | `ros2_ws/src/sentry_slam/test/test_map_persistence.py` |
| R3-05 | P0 | OPEN_NOT_VERIFIED | 配准退化与历史优化证据 | `tests/test_icp_repeated_structure.py` |
| R3-06 | P1 | PASS_WITH_LIMITS | 评价口径与实验隔离 | `tools/run_provenance.py` |
| R3-07 | P0 | PASS_WITH_LIMITS_FFMPEG_MISSING | 图像、依赖锁定和恢复 | `manifests/V016_DEPENDENCY_LOCK.json` |
| R3-08 | P0 | PENDING_HUMAN_REVIEW | 人工评审和答辩 | `runs/v016_overnight/HUMAN_REVIEW_GATE_RELEASE.json` |

## V015.4-R2 Independent Validation

| ID | Priority | Status | Task | Evidence |
|---|---|---|---|---|
| R2-COORDINATE-REVIEW | P0 | BLOCKED_PENDING_HUMAN_REVIEW | base_link 到 SLAM 平面坐标变换 | `runs/v015_4_r2_validation/COORDINATE_CONTRACT_AUDIT.json` |
| R2-CONTROLLED-ROS-SAFETY | P0 | NOT_TESTED_PENDING_SAFETY_APPROVAL | 受控 Isaac 安全故障注入 | `runs/v015_4_r2_validation/R2_ROS_FAULT_INJECTION.json` |
| R2-REPEATED-STRUCTURE-ICP | P0 | PENDING_HUMAN_REVIEW | 重复结构与错误对应 ICP | `ros2_ws/src/sentry_slam/test/test_slam_geometry.py` |
| R2-MESSAGE-INTEGRATION | P1 | LOCAL_PASS / REMOTE_ROS_MESSAGE_PASS | 真实 ROS 消息级回归 | `runs/v015_4_r2_validation/GITHUB_CI_R2_RUN3_PASS.json` |
| R2-MAP-TRANSACTION | P0 | PASS_WITH_LIMITS | 原子地图交换与故障路径 | `ros2_ws/src/sentry_slam/test/test_map_persistence.py` |

## V015.4-R1 Core Remediation

| ID | Priority | Status | Task | Evidence |
|---|---|---|---|---|
| R1-C01 | P0 | UNIT_TEST_PASS / BLOCKED_HISTORICAL / PENDING_HUMAN_REVIEW | 占据射线原点 | `runs/v015_4_r1_static_validation/HISTORICAL_ORIGIN_AUDIT.json` |
| R1-C02 | P0 | STATIC_FIX_VERIFIED / UNIT_TEST_PASS / ROS_PARAMETER_PASS | 参数契约 | `manifests/ROS_PARAMETER_SNAPSHOT.json` |
| R1-C03 | P0 | STATIC_FIX_VERIFIED / UNIT_TEST_PASS / SIMULATION_NOT_TESTED | SLAM 时间预测 | `ros2_ws/src/sentry_slam/test/test_slam_geometry.py` |
| R1-C04 | P1 | STATIC_FIX_VERIFIED / UNIT_TEST_PASS / HUMAN_REVIEW_REQUIRED | 点云预处理语义 | `ros2_ws/src/sentry_slam/test/test_preprocess_helpers.py` |
| R1-C05 | P0 | STATIC_FIX_VERIFIED / UNIT_TEST_PASS / HUMAN_REVIEW_REQUIRED | ICP 质量与退化 | `ros2_ws/src/sentry_slam/test/test_slam_geometry.py` |
| R1-C06 | P0 | UNIT_TEST_PASS / SIMULATION_NOT_TESTED | 在线/历史同源语义 | `ros2_ws/src/sentry_slam/test/test_slam_geometry.py` |
| R1-C07 | P0 | STATIC_FIX_VERIFIED / UNIT_TEST_PASS / HUMAN_REVIEW_REQUIRED | TF 与 Ground Truth 时间语义 | `ros2_ws/src/sentry_fusion/test/test_tf_timestamp_bridge.py` |
| R1-C08 | P1 | STATIC_FIX_VERIFIED / UNIT_TEST_PASS / SIMULATION_NOT_TESTED | Fusion 有界队列 | `ros2_ws/src/sentry_fusion/test/test_fusion_helpers.py` |
| R1-C09 | P1 | STATIC_FIX_VERIFIED / UNIT_TEST_PASS | Image.step 兼容 | `ros2_ws/src/sentry_fusion/test/test_fusion_helpers.py` |
| R1-C10 | P0 | STATIC_FIX_VERIFIED / UNIT_TEST_PASS / HUMAN_REVIEW_REQUIRED | 逐样本运动安全状态机 | `tests/test_safety_state_machine.py` |
| R1-C11 | P0 | UNIT_TEST_PASS / IDEMPOTENT_STOPPED / LIVE_CONFIRMATION_NOT_TESTED | 停车确认 | `runs/v015_4_r1_static_validation/STOP_RECEIPT.json` |
| R1-C12 | P0 | UNIT_TEST_PASS / COPY_MIGRATION_PASS / PENDING_HUMAN_REVIEW | 地图持久化保护 | `runs/v015_4_r1_static_validation/MAP_MIGRATION_RESULT.json` |
| R1-C13 | P1 | STATIC_FIX_VERIFIED / UNIT_TEST_PASS / NEW_RUN_NOT_TESTED | 实验追溯 run_id | `tests/test_run_provenance.py` |
| R1-R13 | P2 | PARTIAL | SLAM/Fusion 模块化 | `docs/audit/V015_4_CODE_AUDIT.md` |
| R1-R14 | P1 | LOCAL_PASS / REMOTE_CI_PASS | 自动化测试及 CI | `runs/v015_4_r1_static_validation/GITHUB_CI_RUN3_PASS.json` |

## V015.4 Feature Development Queue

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

## 2026-12-06 持续整改检查点

本轮已完成软件整改和165项安装回归。新队列见 project_memory/TASK_QUEUE.json 的 night_tasks；当前阻塞是现有Isaac会话访问与资产完整组合，人工审核不变。报告：reports/NIGHT_20261206_ENGINEERING_REPORT.md。
