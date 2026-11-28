# V015 传感器输入契约

## 原始 Topic

- LiDAR：`/sentry/lidar/points`，`sensor_msgs/msg/PointCloud2`，帧 `mid360_link`。
- IMU：`/sentry/imu`，帧 `imu_link`。
- 相机：`/sentry/camera/image_raw` 与 CameraInfo。
- 关节：`/sentry/joint_states`。
- 轮式 odom：`/sentry/odom`。
- 仿真时钟：`/clock`。
- Ground Truth：`/sentry/ground_truth/odom`，仅用于评价，不进入估计器。

## LiDAR 限制

RTX 传感器是工程旋转扫描代理，不是 Livox MID-360S 的真实非重复扫描模型。PointCloud2 当前字段为 XYZ，没有可信逐点时间或逐点回波时间。

因此：

- 允许帧级同步和帧级运动补偿。
- 不伪造均匀逐点时间。
- 不宣称完成真实逐点 deskew。

## IMU 限制

IMU 位于 Yaw 刚体上的 MID-360 内部安装位置。V015 基础模式保持云台零位并通过 TF 将 IMU 姿态投影到 `base_link`。真实硬件噪声、零偏和安装误差仍为未测。

## 时间语义

所有 ROS 节点启用 `use_sim_time=true`。Stop/Play 后接受时钟回退，预处理器
丢弃旧纪元点云，SLAM 清空地图、位姿、关键帧和回环候选。

融合优先查询图像与 LiDAR 的原始 header.stamp。如果最新 TF 尚早于请求时间，
只在 0.20 s 上限内查询 TF 的“最新公共时刻”，禁止未来外推，并在 stats 中
分别记录 `tf_clamped_lookups`、样本滞后和最终放弃帧。

