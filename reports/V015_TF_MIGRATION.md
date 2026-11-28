# V015 TF 架构迁移

## 目标结构

```text
map
└── odom
    └── base_link
        ├── steer_*_Link -> wheel_*_Link
        └── yaw1_Link
            ├── pitch_Link -> camera_link -> camera_optical_frame
            └── MID360_Mount -> mid360_link -> imu_link
```

## 所有权

- `map -> odom`：V015 SLAM 节点。
- `odom -> base_link`：V015 SLAM 节点使用轮式里程计局部位姿发布。
- `base_link ->` 机械子树：Isaac TF 桥唯一转发。
- Ground Truth：`world -> base_link` 从主 `/tf` 移除，发布到隔离的 `/tf_ground_truth`。
- Ground Truth 位姿消息仍为 `/sentry/ground_truth/odom`，只供评价。

## 防止多父节点

V015 的 TF 桥参数 `drop_world_base_from_tf=true` 删除 Isaac 的 `world -> base_link` 主树边，避免它与 `odom -> base_link` 冲突。隔离真值边不进入估计 TF 树。

## 传感器动态关系

- LiDAR 与 IMU 固定在 `yaw1_Link` 刚性总成上。
- 相机固定在 `pitch_Link` 后。
- 相机与 LiDAR 的相对姿态动态变化；融合节点按图像和 LiDAR 各自真实时间分别查询，再组成 `T_camera(t_image)_from_lidar(t_lidar)`。

