# 机器人视觉模型重建

状态：`PASS_WITH_LIMITS`

## 结果

沿用冻结 V015.2 的高精度和轻量 URDF 证据；11 links、10 joints、mesh 文件边界和路径检查均通过。本轮没有修改 PhysX 碰撞、质量、惯量或传感器安装。

## 证据

- `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-2/runs/robot_model/MODEL_VERIFY.json`
- `STATUS.json`
- `TEST_MATRIX.json`

## 约束

本版本没有把 Ground Truth 作为估计器、建图、回环或位姿图约束，也没有通过
设置机器人世界位姿制造运动。任何未达门禁的结果均保留为 FAIL 或 BLOCKED。
