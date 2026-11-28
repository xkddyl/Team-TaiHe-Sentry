# V015.4 概率占据地图积分根因与修复

## 1. 结论

历史问题根因已定位，积分语义已修复。全场地 90% 覆盖门禁仍未通过。

历史正式地图保持：

- 19200 个栅格；
- FREE=304；
- OCCUPIED=40；
- UNKNOWN=18856；
- 冻结 920 格评价区域覆盖率 22.174%。

本轮没有缩小评价分母，也没有用 CAD 或 Ground Truth 填充未知区域。

## 2. 根因

### 2.1 历史关键帧过度稀疏

历史 `keyframe_scans.npz` 中 152 帧共计只有约 24031 个点，单帧中位数
159 点。在线 LiDAR 原始帧通常有数千至上万点，但关键帧存储前使用
`loop_keyframe_voxel_size_m=0.20` 下采样，导致角度射线结构被大幅合并。

### 2.2 每三条射线只积分一条

历史 `occupancy_ray_stride=3` 在已经稀疏的关键帧点上继续丢弃三分之二。
离线审计中，152 个关键帧最终只有 6307 条射线进入地图范围。

### 2.3 三维射线与二维障碍层关系错误

旧实现把 `z <= max_height` 的所有点都作为二维射线终点，并对整条二维线段
更新 FREE。它没有严格求射线与 `0.12–1.50 m` 障碍高度带的实际交集：

- 射线从高处越过障碍层时，不应把下方区域无条件标为 FREE；
- 射线尚未进入高度带时，不应更新高度带内栅格；
- 只应在真实高度带段内更新 FREE；
- 只有实际返回端点位于高度带内时，才允许标记 OCCUPIED。

### 2.4 路线观测足迹狭窄

历史路线真实累计约 38.34 m，但关键帧端点主要沿一条宽度不足 0.6 m 的
带状区域分布。即使积分完全正确，单纯同一走廊往返也不能覆盖冻结区域 90%。

## 3. 修改

- `loop_keyframe_voxel_size_m`：0.20 -> 0.10；
- `occupancy_ray_stride`：3 -> 1；
- 对每条三维射线求解与障碍高度带的进入/离开参数；
- 只积分进入和离开高度带之间的二维投影；
- 仅当真实端点位于高度带内时标记 OCCUPIED；
- 未观测栅格继续保留 UNKNOWN；
- 增加墙面、高处回波、低处回波和未知区域单元测试。

没有使用场地 CAD 填图，没有使用 Ground Truth 估算位姿，没有通过形态学
膨胀、闭运算或滤波制造覆盖。

## 4. 单元验证

新增测试构造：

- 原点高度 0.60 m；
- 障碍高度带 0.12–1.50 m；
- 墙面回波；
- 高处回波；
- 地面以下回波；
- 无观测区域。

测试要求：

- 高度带内墙面端点被标记；
- 高处和低处回波只更新真实高度带段；
- 障碍高度带外的端点不得被标为 OCCUPIED；
- 无观测区域保持 UNKNOWN。

结果：`9 passed`。

## 5. 聚焦 A/B

同一类低速度运动条件下的观测密度：

| 版本 | 帧数 | 已观测栅格 | 每帧新增观测密度 |
|---|---:|---:|---:|
| 旧 stride=3、关键帧 0.20 m | 611 | 232 | 0.3797 cell/frame |
| 新 stride=1、关键帧 0.10 m、高度带交集 | 144 | 168 | 1.1667 cell/frame |

聚焦观测密度提高约 3.07 倍。该结果只证明积分链改善，不能冒充全场地
90% 覆盖率。实际覆盖率需要新的多区域路线和新地图生成后才能评价。

## 6. 保留历史证据

- `runs/occupancy_root_cause/RESULT.json`
- `runs/occupancy_root_cause/KEYFRAME_AUDIT.csv`
- `runs/occupancy_mapping/RESULT.json`
- `runs/occupancy_mapping/occupancy_cells.csv`
- `maps/rmul2027_3v3_v015_3/map.pgm`

未覆盖或改写历史 FAIL。

## 7. 当前状态

- 地图索引和原点：`PASS_WITH_LIMITS`；
- 真值隔离：`PASS`；
- 高度带几何语义：`PASS`；
- 聚焦观测密度：`PASS`；
- 全场地 90% 覆盖率：`FAIL`，等待多区域建图；
- 历史 920 格评价分母：`PRESERVED`。

## 8. 复现

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
pytest -q ros2_ws/src/sentry_slam/test
./START_V015_3_HEADLESS_MAPPING.sh
python3 tools/run_v015_4_timeout_stop.py
ros2 topic echo /sentry/slam/status --once --field data
./STOP_V015_3_ALL.sh
```

## 9. 回退

回退时将 `occupancy_ray_stride` 恢复为 3、关键帧体素恢复为 0.20 m，并恢复
旧 `integrate_occupancy`。不得覆盖或删除旧地图和失败回执。
