# V015 LiDAR 预处理

## 输入

`/sentry/lidar/points` 原始 360° 点云不被覆盖。

## 处理

1. 读取有限 XYZ。
2. 使用 TF 将 `mid360_link` 点云转换到 `base_link`。
3. 应用 0.35 m 近场机器人盲区/自身过滤。
4. 在 base_link 坐标中删除 CAD 地面平面对应的局部 `+Y > 0.08 m` 点，避免纯地面平面主导 ICP。
5. 0.08 m voxel downsample。
6. 保留原始时间戳。

## 输出

- 点云：`/sentry/slam/points_filtered`。
- 诊断：`/sentry/slam/preprocess_status`。

诊断分别记录 raw、finite、range、self/ground removal 和最终点数。

## 限制

RTX 点云没有可信逐点采集时间，预处理不会生成伪逐点时间。地面过滤平面来自已知机器人坐标系和 CAD 向上方向，不是依据 Ground Truth 动态位姿。

