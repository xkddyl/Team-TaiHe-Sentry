# 可迁移备份

状态：`PASS`

## 结果

relocated backup verification: V015_3_RELOCATED_BUILD_AND_HEADLESS_SMOKE_PASS

## 证据

- `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/portable_migration/RESULT.json`
- `STATUS.json`
- `TEST_MATRIX.json`

## 约束

本版本没有把 Ground Truth 作为估计器、建图、回环或位姿图约束，也没有通过
设置机器人世界位姿制造运动。任何未达门禁的结果均保留为 FAIL 或 BLOCKED。
