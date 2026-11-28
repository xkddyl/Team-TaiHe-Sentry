# V015 三维建图

## 数据来源

- 传感器：`/sentry/lidar/points`。
- 位姿：V015 自身估计的 `map -> base_link`。
- 禁止使用 Ground Truth 或 USD 网格生成地图。

## 地图

- Topic：`/sentry/slam/map_points`、`/sentry/slam/local_map`。
- 地图体素：0.10 m。
- 最大点数：250,000。
- 保存格式：PCD、PLY 和 NumPy 中间文件。
- 地图目录：`maps/rmul2027_3v3/`。

地图只包含真实 LiDAR 观测点；未知区域不做 CAD 补洞。

## 已知限制

RTX 代理是帧级旋转扫描，不含可信逐点时间，地图中不宣称已消除扫描运动畸变。

