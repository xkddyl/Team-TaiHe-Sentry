# 动态雷视投影精度

状态：`BLOCKED`

## 结果

strict products pass; independent dynamic pixel truth unavailable

## 证据

- `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-2/runs/dynamic_projection_accuracy/RESULT.json`
- `STATUS.json`
- `TEST_MATRIX.json`

## 约束

本版本没有把 Ground Truth 作为估计器、建图、回环或位姿图约束，也没有通过
设置机器人世界位姿制造运动。任何未达门禁的结果均保留为 FAIL 或 BLOCKED。
