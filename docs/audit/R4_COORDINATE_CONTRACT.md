# R4 机械坐标契约静态审计

状态：`BLOCKED_PENDING_HUMAN_REVIEW`

## 已由现有资产和回执支持

- `assets/external/robot/Sentry_fixed_2/payloads/base.usda` 包含
  `base_link`、四舵轮、`yaw1_Link`、`yaw2_Link`、`pitch_Link` 层级。
- `preprocess.py::filter_base_points()` 将 base 局部 `+Y` 方向用于地面点判断，
  即当前过滤语义把近似局部 `-Y` 视为底盘上方向。
- `runs/v014_1_speed/RESULT.json` 的历史姿态四元数，在 ROS `x,y,z,w`
  解释下，将局部 `[0,-1,0]` 映射到世界
  `[0.000408, -0.005816, 0.999983]`，与世界中 `+Z` 对齐。
- 正式地图 152 个关键帧的历史位姿仍采用绕 Z 的二维平面形式。

来源哈希见
`runs/v016_r4/20261130T003726_CST/R4-01_SOURCE_HASHES.sha256`。

## 数学关系

当前 SLAM 变换形式为：

```text
p_world = Rz(yaw) * p_base + t
```

若物理 base 的 up 轴为局部 `-Y`，完整关系应为：

```text
p_slam  = R_slam_from_base * p_base
p_world = Rz(yaw) * p_slam + t
```

一个候选矩阵为：

```text
R_slam_from_base =
[1  0  0
 0  0  1
 0 -1  0]
```

该矩阵把局部 `-Y` 映射到 `+Z`，但尚不能证明：

- 机械坐标轴的最终符号是否与历史仿真姿态完全一致；
- `base_link` 原点是否就是机械负责人批准的底盘参考点；
- 云台每帧姿态应如何组合进历史关键帧；
- 历史关键帧缺少采集时刻机械状态时是否还能精确重建。

因此本轮没有把候选旋转写入正式运行配置，也没有重积分正式地图。

## 独立验证方案

1. 机械负责人对 `base_link` 三轴、原点和底盘上方向签字确认。
2. 在设计姿态下选择可解析的 3 个非共线点，验证
   `R_slam_from_base` 的符号和旋转方向。
3. 对同一 LiDAR 点分别执行“当前直接变换”和“候选固定旋转”，比较
   世界坐标高度残差、地面平面法向和占据射线端点。
4. 仅在人工批准后修改在线与历史重建的共同坐标适配层。
5. 历史关键帧若缺少测量时 TF，继续保持不可恢复，不使用当前姿态回填。

## 结论

静态证据足以证明当前存在轴约定冲突，但不足以授权修复方向。R4-01 保持
`BLOCKED_PENDING_HUMAN_REVIEW`，不得据此宣布定位或地图性能改善。
