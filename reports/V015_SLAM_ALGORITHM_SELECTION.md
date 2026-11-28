# V015 SLAM 算法选型

## 本机依赖审计

- ROS 2 Jazzy。
- PCL 1.14 及 `pcl_ros`。
- Eigen 3.4。
- Ceres 2.2。
- `slam_toolbox` 2.8.5。
- `robot_localization` 3.8.3。
- Nav2 Jazzy 包。
- 本机存在 Point-LIO 源码和冻结合成数据的原生数值执行回执。

## 候选比较

| 方案 | 优点 | 当前数据契约问题 | 决策 |
|---|---|---|---|
| Point-LIO | 紧耦合 LiDAR-IMU，成熟 30 状态滤波 | 上游 ROS 封装依赖 Livox CustomMsg；当前 RTX 代理没有可信逐点时间；零时间字段会触发算法内部运动模型，不能宣称为真实 deskew | 不作为本轮已通过主链 |
| SLAM Toolbox | Jazzy 原生、回环和地图保存成熟 | 需要二维 LaserScan；3D 点云直接压平成 Scan 会丢失高地、坡道和隧道 | 保留为后续二维对照 |
| robot_localization | 成熟的多源状态估计 | 本身不做 LiDAR scan-to-map，不能单独形成 SLAM | 保留为后续 EKF/UKF 候选 |
| 自实现帧级 scan-to-map 基线 | 可直接消费当前 XYZ 点云；可明确保持 wheel odom/IMU 先验，并对退化 ICP 做拒止 | 不是紧耦合 Point-LIO；不能使用逐点时间去畸变 | V015 基础建图采用 |

## 选择

V015 使用：

```text
MID-360 RTX PointCloud2
  -> 固定机器人包络和地面过滤
  -> voxel downsample
  -> frame-level point-to-point scan-to-map ICP
  + 轮式里程计平移/航向预测
  + IMU 姿态航向互补约束
```

该方案明确命名为 `FRAME_LEVEL_LIDAR_ICP_WITH_IMU_WHEEL_PREDICTION`。它不是 FAST-LIO2、Point-LIO 或其它紧耦合算法的替代声明。

## 选择原因

当前 RTX MID-360 代理只有帧级时间戳，逐点时间不可信。选择帧级基线可以：

1. 使用真实 LiDAR 观测建立三维地图。
2. 不伪造逐点时间。
3. 以真实轮式里程计和 IMU 提供运动先验。
4. 对退化或错误 ICP 更新执行拒止，而不是让位姿静默漂移。
5. 为后续接入具备真实逐点时间的数据保留清晰替换接口。

