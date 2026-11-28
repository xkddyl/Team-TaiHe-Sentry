# V015 IMU 审计

## 安装

- Prim：`/Sentry/Geometry/base_link/yaw1_Link/MID360_Mount/mid360_link/imu_link/imu_sensor`
- Frame：`imu_link`
- 机械父级：`mid360_link`
- 随动关系：随 `yaw1_joint`；不随相机 `pitch_joint`

## 使用方式

V015 使用 IMU 角速度增量维护相对航向，并以配置中的
`imu_yaw_weight=1.0` 覆盖轮式航向预测。LiDAR 平面更新仍经过单帧和累计修正门限。
当前是帧级 LIO 基线，不包含 IMU 预积分中的偏置、速度或重力状态。

## 限制

- Isaac 仿真 IMU 协方差数组当前为零，不能作为真实器件噪声指标。
- 真实噪声密度、随机游走、尺度误差和安装误差未测，状态 `BLOCKED`。
- 由于 LiDAR 和 IMU 都随 Yaw 刚体运动，两者相对关系在本基础模式中可视为固定；相机 `pitch_joint` 不改变 LiDAR-IMU 机械关系。

