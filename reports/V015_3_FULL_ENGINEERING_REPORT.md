# RoboMaster 2027 Sentinel V015.3 完整工程报告

生成时间：`2026-11-28T08:36:27.704542+00:00`  
工程：`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3`  
冻结基线：`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-2`  
总体结论：`V015_3_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION`

## 摘要

V015.3 从冻结的 V015.2 派生，没有覆盖历史版本。自定义 LiDAR-IMU-轮式
SLAM 保留帧级 ICP、IMU/轮速预测、真实扫描回环和 SE(2) 位姿图。本轮修复
地图加载/保存后占据栅格不能从完整关键帧历史重建的问题，完成位姿图优化
前后同一批关键帧的独立 Ground Truth 评价，纠正物理遮挡评价的像素方向，
并执行静止同姿态 LiDAR 扫描 A/B、当前全场地真实 PhysX 路线、速度与方向
运动回归、地图重定位和长时间运动测试。

本轮没有把 Ground Truth 注入估计器、建图、回环或位姿图约束，也没有在
运动测试中设置机器人世界位姿。

## 任务验收矩阵

| 编号 | 任务 | 状态 | 核心结果 | 证据 |
|---|---|---|---|---|
| 01 | 机器人视觉模型重建 | PASS_WITH_LIMITS | 11 links and 10 active joints verified in inherited high/light URDFs. | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-2/runs/robot_model/MODEL_VERIFY.json` |
| 02 | LiDAR 几何与扫描代理 | PASS_WITH_LIMITS | Raw PointCloud2 and TF structure pass. Density property A/B is inconclusive; no sensor rotation. | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/lidar_scan_ab/RESULT.json` |
| 03 | 30-60 m 全场地 SLAM | FAIL | 38.340811 m; ATE 0.107961 m; 4945/5591 time-matched; coverage gate remains open | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/full_field_mapping/RESULT.json` |
| 04 | 历史位姿图优化 | PASS_WITH_LIMITS | 150 keyframes; pre/post ATE 0.257064/0.256818 m | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/pose_graph_truth_eval/RESULT.json` |
| 05 | 二维概率占据地图 | FAIL | 40 occupied, 304 free, 0.221739 coverage | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/occupancy_mapping/RESULT.json` |
| 06 | 1.068 m/s 速度异常 | FAIL | 0.5 m/s average 0.5319789522657765 m/s; swerve timeout-stop gate fails | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/v014_1_speed/RESULT.json` |
| 07 | 相机 writer 与吞吐 | FAIL | current unique camera frames 0.7999917416319918 Hz; inherited 11-probe mean 1.090389048951124 Hz; 5 Hz gate fails | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/camera_performance/v015_3_during_soak.json` |
| 08 | 动态雷视像素精度 | BLOCKED | strict products pass; independent dynamic pixel truth unavailable | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-2/runs/dynamic_projection_accuracy/RESULT.json` |
| 09 | 物理遮挡点级验证 | PASS | precision 0.997196; recall 0.898905; leakage 0.015464 | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/occlusion/RESULT.json` |
| 10 | 严格双时刻 TF | PASS_WITH_LIMITS | no approximate TF fallback; latest capture quality INTERPOLATED | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/tf_audit/RESULT.json` |
| 11 | 后台进程与安全停止 | PASS | project-owned stop, intentional STOPPED state and GPU release verified; map safety V015_3_FORMAL_MAP_OVERWRITE_PROTECTION_PASS | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/shutdown_validation/RESULT.json` |
| 12 | 历史文件清理 | PASS | bounded cleanup reduced 2097578920 bytes; runtime logs archived and verified | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/maintenance/RESOURCE_BEFORE_AFTER.json` |
| 13 | 可迁移备份 | PASS | relocated backup verification: V015_3_RELOCATED_BUILD_AND_HEADLESS_SMOKE_PASS | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/portable_migration/RESULT.json` |
| 14 | 综合验收 | FAIL | V015_2_600S_SEGMENTED_MOTION_SOAK_PASS | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/v015_2_motion_soak/RESULT.json` |
| 15 | GitHub 归档 | PASS_WITH_LIMITS | private handoff release published: https://github.com/xkddyl/Team-TaiHe-Sentry/releases/tag/v015.3-handoff.1 | `/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/GITHUB_RELEASE_STATUS.json` |

## 建图和定位

当前全场地测试真实 PhysX 路程为 `38.340811171520954` m，
SLAM 路程为 `38.6907768232645` m。冻结评价区域、0.1 m
分辨率和 90% 覆盖门限未改变。匹配样本为
`4945/5591`，
ATE RMSE 为 `0.10796059700578198` m，ATE P95 为
`0.2041577287035904` m。ATE 门禁通过，但时间匹配率和区域覆盖
门禁未通过，因此任务 03 为 `FAIL`。

二维地图保留 `FREE=0`、`OCCUPIED=100`、`UNKNOWN=-1`。当前地图为
`OCCUPIED=40`、
`FREE=304`、
`UNKNOWN=18856`，冻结区域覆盖
`0.2217391304347826`。没有用 CAD 填充未知区。

历史 38.328 m、150 个关键帧地图只有 179 个已知栅格。逐关键帧审计定位到
两个相互独立的问题：旧 `load_map` 未从关键帧历史重建占据地图；修正后，
151 个关键帧也只有 408 个实际观测栅格。88 个关键帧没有贡献新栅格，114
个关键帧最多贡献一个栅格。扫描端点横向范围仅约
`-0.47616374860526506` 至
`0.10605521946714684` m，说明真正
限制来自狭窄重复观测足迹，而不是地图索引或位姿图重建丢帧。

## 位姿图

当前图包含 151 个关键帧、151 条里程计边、
64 条回环边，共执行 64
次优化。SciPy `least_squares`、SE(2) 和 `soft_l1` 继续作为基础实现。

同一批 `150` 个历史关键帧的独立同步评价：

| 指标 | 优化前 | 优化后 |
|---|---:|---:|
| ATE RMSE (m) | 0.25706350573347886 | 0.2568176743033221 |
| RPE 平移 RMSE (m) | 0.374459818824243 | 0.3747486876455892 |
| RPE 旋转 RMSE (rad) | 0.0021433102067990933 | 0.002140498850739021 |
| 图代价 | 0.07669319974204719 | 0.06474728642503319 |

图代价下降，但 ATE 和 RPE 平移略有增加；地图对称最近邻 RMSE 为
`0.0032791503323557885`
m。因此报告为 `PASS_WITH_LIMITS`，不能声称图优化改善绝对定位精度。

## 雷视投影与物理遮挡

严格双时刻变换使用
`T_C(t_image) from L(t_lidar) = T_C(t_image) from odom * T_odom from L(t_lidar)`。
最新快照为 `INTERPOLATED`，近似回退为 0。没有可信逐点时间，因此没有
声称逐点 deskew。独立动态像素 RMS 仍为 `BLOCKED`。

遮挡验证再次检查 RTX `distance_to_image_plane`、设备像素、内参、时间戳、
光学坐标及数据关联。独立 Replicator RGB 与 ROS 图像的相关性唯一选择
`HORIZONTAL_FLIP` 像素方向，随后在未把 RTX 深度输入融合器的条件下评价：

- Precision：`0.997196261682243`
- Recall / visible retention：`0.8989048020219039`
- Leakage：`0.015463917525773196`
- UNKNOWN ratio：`0.002167630057803468`
- TP/FP/TN/FN：`1067` /
  `3` /
  `191` /
  `120`

旧 V015.2 真实失败回执 TP=1561、FP=105、TN=0、FN=0 已独立保留，未被覆盖。

## LiDAR 扫描代理

没有旋转 MID-360 安装变换，也没有更改持久资产。相同姿态将暴露的
`numRaysPerLine` 从 500 改为 1000 和 2000 后，平均点数约为
10003.28、10003.25、10020.72，水平 2 度分箱覆盖约 81.79%、82.22%、
82.14%，垂直覆盖约 14.49%、14.48%、14.50%。该属性没有成为有效的实时
扫描配置开关，测试恢复 500。结论是不做没有证据的安装旋转；RTX 旋转代理
仍然不能冒充真实 Livox 非重复扫描。

## 运动与长测

速度回归的四档稳态平均值为：

| 指令 (m/s) | 平均速度 (m/s) | 峰值记录 (m/s) | 停车距离 (m) |
|---:|---:|---:|---:|
| 0.2 | 0.20897226628237434 | 0.40003726085097363 | 0.05599585615923927 |
| 0.3 | 0.31867713230322386 | 0.5991479250627942 | 0.11308257321605103 |
| 0.4 | 0.4126882086996031 | 0.7970553478662016 | 0.1961751630444185 |
| 0.5 | 0.5319789522657765 | 0.9981291802118369 | 0.30963153678217803 |

四档速度、停车距离、四轮接触和姿态门禁通过。但方向运动专项的
`timeout_stop` 仍为 false，因此任务 06 不能整体标为 PASS。

600 秒长测回执：`V015_2_600S_SEGMENTED_MOTION_SOAK_PASS`，实际墙钟
`601.5104356970041` s，真实路程
`40.81319167127371` m。若本轮回执缺失，不得使用历史值冒充本轮。

## 地图保存与重定位

地图加载消息：`loaded 9146 points, 151 keyframes, 215 pose-graph edges; rebuilt 379 known cells`。重定位状态为
`V015_MAP_LOAD_RELOCALIZATION_PASS`。当前地图文件位于
`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/maps/rmul2027_3v3_v015_3`。

关闭安全修复发现并复现了一个地图保护缺陷：后续 Fusion 会话停止时会调用
正式地图保存，并用 6 个短会话关键帧覆盖完整历史地图。现在管理器只在
MAPPING 模式停止时保存地图，SLAM 节点同时拒绝对更多历史关键帧进行小会话
覆盖。修复后正式地图在 Mapping 停止时为
`152`
个关键帧，Fusion 停止后仍为
`152`
个关键帧；状态为 `V015_3_FORMAL_MAP_OVERWRITE_PROTECTION_PASS`。

## IMU、TF 与后台运行

TF 审计状态为 `V015_TF_AUDIT_PASS`。IMU 墙钟样本数
`610`，仿真相邻间隔
`0.016666411999999298` 至 `0.016666889999999768` s。
IMU covariance 未提供，因此硬件噪声模型仍为 `NOT_VALIDATED`。

默认建图模式关闭相机、融合、Isaac GUI 和 RViz2；融合模式保留真实相机与
RTX LiDAR。状态脚本将用户主动停止识别为 `STOPPED`，非预期故障才是
`ERROR`。

## 原始机械源文件与备份

在授权 RoboMaster 目录中找到：

- 1 个唯一 STEP 整机装配源文件。
- 4 个唯一 MID-360 STEP/STP 文件。
- SLDASM：`NOT_PRESENT`。
- SLDPRT：`NOT_PRESENT`。
- IGES/IGS/X_T：`NOT_PRESENT`。

上述 STEP 文件已经存在于受保护的 `SENTRY_ASSETS_BACKUP.tar.zst`。
OBJ、STL、USD 与轻量网格没有被称为原始 CAD。机械源文件仅本地保存，
不得未经授权上传 GitHub。

## 已知失败和阻塞

- 全场地区域覆盖率 `0.2217391304347826`，低于冻结 90%。
- 时间匹配率 `4945/5591`，低于冻结 95%。
- 相机独立新帧率本轮长测并发采样
  `0.7999917416319918` Hz；历史
  11 次重启均值 `1.090389048951124` Hz，
  均低于 5 Hz。
- 方向运动 `timeout_stop=false`。
- 独立动态像素误差 `BLOCKED`。
- 实机相机/LiDAR/IMU 标定缺少硬件参数和测量数据，`BLOCKED`。
- 跨设备迁移未测试。
- GitHub 无已授权 remote，禁止 tag/push。

## 复现

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
./START_V015_3_HEADLESS_MAPPING.sh
python3 tools/run_v015_2_full_mapping.py
python3 tools/evaluate_v015_3_pose_graph_truth.py
python3 tools/analyze_v015_2_occupancy.py
./START_V015_3_HEADLESS_FUSION.sh
python3 tools/capture_v015_2_occlusion_fusion.py
python3 tools/analyze_v015_2_occlusion.py
python3 tools/audit_v015_3_occlusion_association.py
python3 tools/run_v015_2_motion_soak.py --duration 600
./STOP_V015_3_ALL.sh
./CHECK_V015_3_STATUS.sh
```

## 机器可读状态

- `STATUS.json`
- `TEST_MATRIX.json`
- `runs/final/RESULT.json`
- `ARTIFACT_MANIFEST.json`
