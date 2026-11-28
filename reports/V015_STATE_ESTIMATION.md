# V015 状态估计

## 基线算法

`FRAME_LEVEL_LIDAR_ICP_WITH_IMU_WHEEL_PREDICTION`

输入之间保持独立：

- 轮式 odom：提供平移增量和航向预测。
- IMU：对真实 `/sentry/imu` 角速度做仿真时间积分，以 `imu_yaw_weight=1.0`
  修正轮式预测航向；这是航向互补约束，不是 IMU 预积分。
- LiDAR：帧级 scan-to-map ICP，输出刚体修正。
- 地面与自车近场点：预处理阶段去除，避免平面退化。

## 退化保护

- ICP 对应点少于门限：拒绝更新，保持轮式/IMU 预测。
- 单帧 ICP 修正超过 0.25 m 或 0.20 rad：拒绝。
- 累计 `map -> odom` 修正被限制为 0.25 m / 0.25 rad。
- 地图坐标系使用 `map`，局部位姿使用 `odom`，不使用 Ground Truth。

## 当前限制

- 这是帧级 ICP 基线，不是 Point-LIO 的紧耦合状态滤波。
- RTX 扫描代理没有可信逐点时间，不执行逐点 deskew。
- 初始 planar 模式约束 z、roll、pitch 的估计；坡道模式尚未验证。

