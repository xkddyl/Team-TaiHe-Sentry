# S-ROS-FUSION-01 V015.2 完整工程报告

生成时间：2026-11-27T19:48:01.289479+00:00

总体状态：`V015_2_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION`

本报告从实际运行回执汇总。PASS、FAIL、BLOCKED 与 NOT_TESTED 按冻结门禁原样保留。

# V015.2 任务01：RViz2 完整机械模型及舵轮显示修复

## 背景与问题

V015.1 的 RViz 机械显示曾出现云台三角面交错、手写 cylinder visual、
部分舵轮姿态异常。问题是显示资产和相对路径，不影响 PhysX 碰撞、质量、
惯量或真实机械结构。

## 实施

从当前 Isaac Stage 的实际视觉 Mesh 逐 Link 导出，按 body/frame 排除子级
重复 Mesh，保留真实三角面、材质、缩放和局部变换。分别生成高精度和轻量
显示模型，RViz 默认加载轻量模型。原始 11 刚体、10 活动 DOF 未修改。

## 结果

- 状态：`V015_2_ROBOT_VISUAL_EXPORT_PASS`
- Link 数：`11`
- 高精度模型：`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-2/models/Sentry_V015_2_RobotModel_high.urdf`
- 轻量模型：`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-2/models/Sentry_V015_2_RobotModel_light.urdf`
- 静态验证：`V015_2_ROBOT_MODEL_RECONSTRUCTION_PASS`
- 高精度最大包围盒误差：
  `4.828e-10 m`
- 轻量几何误差均不超过四个体素。
- 使用实时 `base_link -> Link` TF 的 VTK 离屏渲染：
  `V015_2_ROBOT_MODEL_RENDER_PASS`。

修复前截图继承自 V015.1 原始 RViz 失败回执；修复后截图来自本轮导出的真实
Mesh 与实时 TF。动态视频 `videos/V015_2_ROBOT_MODEL_LIDAR_FIX.mp4` 并列展示
修复前和修复后，以及真实 LiDAR 帧数据回放。

## 证据与限制

- `runs/robot_model/RESULT.json`
- `runs/robot_model/MODEL_VERIFY.json`
- `runs/robot_model/render/V015_2_ROBOT_MODEL_ISO.png`
- `runs/robot_model/render/V015_1_BEFORE_RVIZ.png`

本轮未把渲染截图当作 PhysX 验证；四舵轮运动证据来自独立 PhysX 回执。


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


# V015.2 任务03：全场地 SLAM 建图

## 状态

`V015_2_FULL_FIELD_MAPPING_FAIL`。

## 真实结果

- 真实 PhysX 路径：`38.32769367433425` m（冻结窗口 30–60 m）。
- SLAM 路径：`38.315625585218335` m。
- 阶段数：`13`，样本数：`5588`。
- ATE RMSE：`0.12427582970693295` m；P95：
  `0.18147069759838988` m。
- 时间匹配样本：`4964`。
- 四轮接触、历史位姿图、地图保存和最终零命令在本候选通过。

## 未通过门禁

- 轨迹时间匹配率未达到冻结的 95%。
- 冻结评价区域覆盖率只有
  `0.19891304347826086`。
- 最终 ATE 超过冻结的 0.10 m。

因此不可标记全场地建图 PASS。保存的地图由真实 LiDAR 和估计位姿生成，未使用
场地 CAD 作为 SLAM 输入，Ground Truth 仅用于离线评价。失败、边界停止和早期
29.901 m 候选均保存在 `runs/full_field_mapping/failures/`。


# V015.2 任务04：完整历史位姿图优化

## 结果

`V015_2_POSE_GRAPH_OPTIMIZATION_PASS`。

实现使用真实 scan-to-keyframe 回环约束、相邻关键帧约束和 SciPy
`least_squares` 的 SE(2) 鲁棒 `soft_l1` 优化。最终优化实际更新了全部
`150` 个历史关键帧。

- 关键帧：`150`
- 图边：`224`
- 回环边：`74`
- 历史优化次数：`74`
- 代价：`0.07595663553979988 -> 0.06652801933873448`
- 最大历史平移修正：
  `0.026060932965887733` m
- 最大历史旋转修正：
  `0.0047790826879049305` rad

Ground Truth 未进入约束或优化。优化位姿已持久化到
`maps/pose_graph/optimized_keyframes.json`，地图/占据图从优化关键帧重建。

优化前/后的独立 ATE 对比为 `BLOCKED`：原始回执没有保存与每个关键帧同步的
两套独立 Ground Truth 评价位姿，不能用事后假设数据补造。该限制不影响已证明
的历史位姿更新、回环边和代价下降。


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


# V015.2 任务06：1.068 m/s 速度尖峰根因

## 根因

`V015_2_SPEED_SPIKE_ROOT_CAUSE_IDENTIFIED`。

历史 1.0682 m/s 位置差分尖峰由重复/滞后 Ground Truth 位姿后接两样本位移造成，
不是连续 PhysX 刚体真实超速。同时发现旧 `1.07` 轮滑补偿使真实 0.5 m/s 指令
产生约 0.533 m/s 刚体速度；已将补偿校正为 `1.00`。

## 重新测试

`V014_2_FOUR_SWERVE_0P5_MPS_PASS`：

- 0.20 m/s：稳态 `0.1988 m/s`，峰值 `0.2274 m/s`
- 0.30 m/s：稳态 `0.2990 m/s`，峰值 `0.3280 m/s`
- 0.40 m/s：稳态 `0.3981 m/s`，峰值 `0.4158 m/s`
- 0.50 m/s：稳态 `0.4980 m/s`，峰值 `0.5098 m/s`
- 0.5 m/s 停车距离：`0.3013 m`

横移/旋转/复合专项仍为 `V014_2_SWERVE_DYNAMIC_FAIL`：部分方向位移和角速度
不足，因此任务06整体不能标为完整 PASS。原始速度 CSV 和尖峰峰值保留，没有
通过过滤异常样本获得结果。


# V015.2 任务07：相机 Writer 与图像吞吐

## 结果

`V015_2_CAMERA_REGRESSION_FAIL`。

已实际完成：

- 3 次冷启动
- 5 次 Stop/Play
- 3 次 ROS 节点重启

全部 11 个探针都收到真实且时间戳唯一的相机帧，没有把 CameraInfo 或重复旧帧
计为新图像。

- 最低新帧率：`0.49959905382368125` Hz
- 平均新帧率：`1.090389048951124` Hz
- 最高新帧率：`1.3996101022161895` Hz

冻结的 5 Hz 墙钟新帧目标全部 FAIL。继续保留 1440×1080 原始能力和
720×540 预览；投影明确使用 OpenCalib K/D，运行时 CameraInfo 只用于一致性
检查，最大差值 `0.777852 px`，容差 `1.0 px`。

证据：`evaluation/camera_throughput.csv`、
`runs/camera_performance/REGRESSION_RESULT.json`。


# V015.2 任务08：独立动态雷视投影像素精度

## 状态

`V015_2_DYNAMIC_PIXEL_ACCURACY_BLOCKED`。

15 状态测试覆盖静止、Yaw、Pitch、0.2/0.3/0.4/0.5 m/s、横移、旋转和复合
运动，并产生真实 Ground Truth 位移。动态可见点中位数
`373.0`，
最大 `1076`。
图像/LiDAR 最大差 `0.10 s`，产品时间戳最大离散 `0.20 s`。

静态产品完整性为 `V014_2_LIDAR_CAMERA_PROJECTION_PASS`，严格同步为
`V015_2_DYNAMIC_SYNC_VALIDATION_PASS`。

## BLOCKED

独立动态像素 RMS/P95/Max 不可计算：没有与真实点对应的独立移动图像几何真值。
不能把静态内参验证 RMS `0.0656 px` 或板面外参残差 `4.399 mm` 冒充动态投影
误差，也不能让待测投影函数自评价。


# V015.2 任务09：物理遮挡点级验证

## 状态

`V015_2_PHYSICAL_OCCLUSION_FAIL`。

在 session layer 建立前景板与背景平面，使用现有工业相机 RenderProduct 的独立
RTX `distance_to_image_plane` 作为参考；场景不保存回源 USD，完成后删除。

## 实测混淆矩阵

- TP：`1561`
- FP：`105`
- TN：`0`
- FN：`0`
- Precision：`0.9369747899159664`
- Recall：`1.0`
- Leakage：`1.0`

最近一次近距离轴遮挡实验产生 `105` 个 FP，Precision `0.93697`，未达到
`0.95`；由于未得到非零 TN，Leakage 门禁也不能有效通过。原因是近距遮挡容差、
稀疏 LiDAR 与相机视差组合导致前景边界点泄漏。未通过扩大容差掩盖问题。

独立深度、点级 CSV、场景矩阵和真实运行回执均已保留；视频明确标记为真实数据
回放，不冒充实时 GUI 录屏。


# V015.2 任务10：严格 TF 时间同步

## 结果

`V015_2_DYNAMIC_SYNC_VALIDATION_PASS`。

融合严格使用：

```text
T_C(t_image)_from_L(t_lidar)
= T_C(t_image)_from_odom * T_odom_from_L(t_lidar)
```

严格模式下拒绝旧 TF 回退；`odom` 为连续短时参考系。15 状态实测：

- 最大产品时间戳离散：`0.20000000000000284` s
- 最大图像/LiDAR 差：`0.10000000000000853` s
- TF 质量：`INTERPOLATED` 或 `EXACT_TIME`
- `APPROXIMATE_FALLBACK`：`0`
- TF clamped：`0`
- `fusion_id` 和产品时间戳关联存在。

没有可信逐点时间，因此不声称逐点 deskew。动态像素误差仍为独立 BLOCKED 项。


# V015.2 任务11：后台管理、窗口关闭与资源释放

## 结果

`V015_2_SHUTDOWN_AND_RESOURCE_RELEASE_PASS`。

相机监控的右上角关闭、`q`、`SIGTERM` 均已实测退出；关闭监控后融合后台继续
运行。状态机区分 STARTING/RUNNING/DEGRADED/STOPPING/STOPPED/ERROR，主动停止
报告 STOPPED。

最终关闭验证：

- GPU：`1481.0`
  MiB -> `16.0`
  MiB
- 可用内存：`22087700480`
  bytes -> `28187430912`
  bytes
- 停止后项目计算进程：`[]`
- 状态：`STOPPED`

停止使用 PID/CWD/命令行所有权校验，没有宽泛 `pkill`。


# V015.2 任务12：历史文件审计与清理

## 状态

`PASS`。

审计发现 V015.1 历史运行日志约 `9.22 GiB`。清理脚本默认 dry-run；执行
`--apply` 前必须完成归档，并通过 `tar --zstd -t` 和 SHA-256 校验。

- 工程审计文件数：`15603`
- 清理前工程占用：`5390532157` bytes
- 清理后工程占用：`987711398` bytes
- 删除/归档逻辑字节：`13814484076`
- 归档大小：`33604864` bytes
- 文件系统净变化：`13784453120` bytes

冻结 V015.1 的正式源码、报告、地图和回执保留；原场地、OpenCalib、CAD 和唯一
故障证据不删除。每项动作记录在 `maintenance/DELETED_FILES.json`。


# V015.2 任务13：原始资产备份与工程迁移

## 状态

`V015_2_PORTABLE_BACKUP_VERIFY_PASS_WITH_LIMITS`。

本地备份位于 `/home/xkddyl/RoboMaster/Engineering_Backups/`，包含原始机器人
可用资产、上游 USD、场地、OpenCalib、硬件资料、可迁移工程和正式验收证据。

原始机器人 SLDASM/SLDPRT/STEP 装配图为 `NOT_PRESENT`；现有 MID-360S STEP
资料已包含。没有把 USD 简化 Mesh 描述为原始 CAD。

迁移验证使用不同绝对路径解压，检查压缩包 SHA-256、USD 引用、纹理、场景、
OpenCalib、ROS 重建、地图、配置和启动脚本，并执行可行的短时冒烟测试。没有
第二台电脑，因此跨设备实机验证仍为 `NOT_TESTED`。

本地备份与源工程位于同一物理盘，不能抵御整盘故障；未经授权未上传第三方资产。


# V015.2 任务14：综合回归与验收

## 综合状态

`PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION`

## 已通过的实际门禁

- 600 s 全传感器分段运动长测：`V015_2_600S_SEGMENTED_MOTION_SOAK_PASS`，墙钟
  `601.514746195` s，真实路径 `40.79086805699569` m。
- 严格 TF：`V015_2_DYNAMIC_SYNC_VALIDATION_PASS`，产品时间戳最大离散
  `0.20000000000000284` s。
- 历史位姿图：`V015_2_POSE_GRAPH_OPTIMIZATION_PASS`，150 个历史关键帧被更新。
- 主动关机与资源释放：`V015_2_SHUTDOWN_AND_RESOURCE_RELEASE_PASS`。
- 真实 Headless 雷视视频：`V015_2_FUSION_VIDEO_PASS`；容器 FPS 与真实传感器帧率
  分开记录。
- 数据回放视频：`V015_2_DATA_REPLAY_VIDEO_PASS`。

## 未通过

- 全场地覆盖率、时间匹配率和 ATE：FAIL。
- 5 Hz 相机墙钟新帧：FAIL。
- 动态投影像素真值：BLOCKED。
- 物理遮挡精度/泄漏：FAIL。
- 横移/旋转/复合控制专项：FAIL。

未删除或重写失败回执，未在失败后降低冻结门槛。


# V015.2 任务15：GitHub 发布

## 状态

`BLOCKED / GITHUB_REMOTE_REQUIRED`

前置任务存在 FAIL、BLOCKED 和未充分验证的第三方资产授权，因此本轮不建立
`v015.2` 正式发布标签，也不自动 push。Git 本地状态、敏感信息扫描、上传清单
和排除项将保存在 `GITHUB_RELEASE_STATUS.json` 与
`GITHUB_UPLOAD_MANIFEST.json`。

没有覆盖未知 remote、没有 force push、没有付费 LFS、没有把私有 CAD、场地、
OpenCalib 或硬件资料上传。


## 综合结论

- 600 s 分段运动长测：`V015_2_600S_SEGMENTED_MOTION_SOAK_PASS`。
- 全场地建图：`V015_2_FULL_FIELD_MAPPING_FAIL`。
- 位姿图：`V015_2_POSE_GRAPH_OPTIMIZATION_PASS`。
- 二维占据：`V015_2_OCCUPANCY_RAY_INTEGRATION_FAIL`。
- 相机吞吐：`V015_2_CAMERA_REGRESSION_FAIL`。
- 动态像素精度：`V015_2_DYNAMIC_PIXEL_ACCURACY_BLOCKED`。
- 物理遮挡：`V015_2_PHYSICAL_OCCLUSION_FAIL`。
- 最终关机：`V015_2_SHUTDOWN_AND_RESOURCE_RELEASE_PASS`。

本版本不满足正式发布门禁，未执行 GitHub 正式上传或 `v015.2` 标签。
