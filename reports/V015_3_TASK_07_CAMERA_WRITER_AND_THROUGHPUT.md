# 相机 writer 和吞吐

状态：`FAIL`

## 结果

current unique camera frames 0.7999917416319918 Hz; inherited 11-probe mean 1.090389048951124 Hz; 5 Hz gate fails

## 证据

- `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/camera_performance/v015_3_during_soak.json`
- `STATUS.json`
- `TEST_MATRIX.json`

## 约束

本版本没有把 Ground Truth 作为估计器、建图、回环或位姿图约束，也没有通过
设置机器人世界位姿制造运动。任何未达门禁的结果均保留为 FAIL 或 BLOCKED。
