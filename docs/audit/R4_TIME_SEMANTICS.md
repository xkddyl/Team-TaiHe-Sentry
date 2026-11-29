# R4 SLAM 时间与状态一致性审计

## 生产调用链

`slam_node.py::on_cloud()` 以 `PointCloud2.header.stamp` 作为 LiDAR
测量时刻，并依次执行：

1. `predict(scan_stamp)` 在轮式里程计与 IMU 历史中进行有界插值；
2. 以扫描时刻预测位姿作为 ICP 初值；
3. 用同一扫描时刻的 LiDAR TF 计算传感器原点；
4. 将扫描时刻、位姿和传感器原点共同写入关键帧；
5. 在地图和占据栅格中使用该扫描的世界坐标点。

`interpolate_stamped_transform()` 与 `interpolate_stamped_yaw()` 不进行超间隙
外推。`on_odom()` 遇到重复时间戳时忽略重复样本，遇到回退时清空历史。
`on_imu()` 遇到回退时清空 IMU 历史并重置相对航向。

## 本轮发现并修复的混用

### LiDAR 扫描时刻与“最新里程计”

旧代码在扫描时刻完成 ICP，却用 `latest_odom_matrix` 反算
`map_to_odom`。若里程计回调已经推进到扫描之后，估计位姿属于扫描时刻，
分母却属于更新时刻。现在 `predict()` 保存实际参与插值的
`prediction_odom_matrix`，`blend_map_to_odom()` 只能使用该扫描时刻矩阵，
最终位姿也由该矩阵恢复。

### IMU 初始化与最新里程计

旧代码首次设置 IMU/轮式航向偏置时直接使用 `latest_odom_matrix`，没有检查
该里程计样本的时间。现在只在 IMU 测量时刻能够从历史中完成合法插值时设置
偏置；否则保持为空，等待可信样本。

## 仍未验证的时间语义

- Isaac `/tf_isaac_raw` producer 的实际采集时刻没有独立证据。
- `/clock`、机械状态和 Ground Truth 是否共享同一独立时间基准仍为
  `PENDING_HUMAN_REVIEW`。
- 历史 152 个关键帧没有逐帧 rosbag、TF 和机械状态，不能补猜。
- RTX PointCloud2 没有可信逐点时间，因此 deskew 仍为 `NOT_APPLIED`。
- 本轮只执行消息级离线测试，没有启动 Isaac、机器人或长距离实验。

## 人工审核接口

必须确认以下契约后才能开展定位性能验收：

- 所有预测、TF 查询和关键帧记录使用 LiDAR 测量时刻；
- 输出消息可以带处理时刻，但不得冒充测量时刻；
- 超间隙、重复、回退和 epoch 回退必须 fail closed；
- Ground Truth 只用于独立评价，不进入估计器或回环。
