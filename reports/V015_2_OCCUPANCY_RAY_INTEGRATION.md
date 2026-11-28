# V015.2 任务05：二维概率射线占据地图

## 结果

`V015_2_OCCUPANCY_RAY_INTEGRATION_FAIL`。地图算法为真实 LiDAR 点驱动的
Bresenham 射线和 log-odds 更新：

- 分辨率：`0.1` m
- 高度范围：`[0.12, 1.5]` m
- 占据阈值：`0.62` log-odds
- 空闲阈值：`-0.85` log-odds
- FREE/OCCUPIED/UNKNOWN：
  `139` /
  `40` /
  `19021`

地面回波会积分其实际经过的空闲射线，但低于障碍高度带的端点不会标为
OCCUPIED；未观测单元保持 UNKNOWN。地图从优化关键帧位姿重建。

## Failure

冻结评价区域已知单元覆盖率只有
`0.18478260869565216`，低于 90% 门禁。原因是当前
实际传感器视场和可行路线只覆盖狭窄区域；没有将未观测单元伪标为 FREE。

正式文件为 `maps/rmul2027_3v3_v015_2/map.pgm`、`map.yaml`、
`occupancy_probability.npy` 和 `keyframes/`。
