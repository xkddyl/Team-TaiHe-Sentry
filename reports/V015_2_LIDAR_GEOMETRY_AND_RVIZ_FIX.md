# V015.2 任务02：MID-360 原始点云与异常显示修复

## 结论

`V015_2_LIDAR_GEOMETRY_PASS`。原始 `PointCloud2` 的字段、
`point_step`、XYZ、时间戳和 TF 结构正确。狭窄垂直带状外观对应于实际俯视倾斜
的四层扫描与场地几何，不是已证明的安装方向错误。

## 实测

- Frame：`mid360_link`
- 每帧有限点约 10,000。
- `point_step=12`。
- 多帧水平 10° 覆盖：
  `True` 门禁通过。
- 真实地面回波已被检测。
- 刚体 TF 距离保持误差不超过 `1e-5 m`。

检查覆盖 `mid360_link`、`base_link` 和 `odom`，并直接比较变换前后的几何。
未通过隐藏 PointCloud2 显示来制造通过。RTX 传感器继续按旋转扫描代理描述，
不声称 Livox 非重复扫描或逐点时间。

证据：`runs/lidar_geometry/RESULT.json`、
`runs/lidar_geometry/POINTCLOUD_FRAME_COMPARISON.png` 和 `.npy` 点云。
