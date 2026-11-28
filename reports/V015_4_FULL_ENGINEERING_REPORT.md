# V015.4 全工程报告

## 0. 验收结论

本轮为开发检查点，不是稳定版本。总体：
`V015_4_PARTIAL_ACCEPTANCE_FAIL`。

GitHub 同机异路径灾难恢复通过，跨设备恢复 `NOT_TESTED`。
handoff.3：`https://github.com/xkddyl/Team-TaiHe-Sentry/releases/tag/v015.3-handoff.3`。

## 1. 十二项任务

| 编号 | 任务 | 状态 | 实际结果 |
|---|---|---|---|
| 01 | GitHub 灾难恢复最终验收 | REMOTE_CLEAN_RECOVERY_PASS | 同机异路径远程 clone、Release、LFS、场地、ROS 重建、Mapping、Fusion、正式地图与 STOPPED 全通过；跨设备 NOT_TESTED |
| 02 | 冻结 handoff.3 | PASS | v015.3-handoff.3 私有预发布，源码提交固定，大资产复用 handoff.2 |
| 03 | 底盘超时停车机制 | PASS_WITH_LIMITS | 三次独立真实 PhysX 测试通过；最终四轮目标为 0，通信中断/节点异常重启未复测 |
| 04 | SLAM 积压与实时性 | FAIL | 总处理 P95 18.061 ms，回调间隔 P95 0.245 s；在线图优化默认延迟到地图保存；轨迹时间匹配仍 88.45% FAIL |
| 05 | MID-360 代理与观测 | PASS_WITH_LIMITS | 实际 40 线 ROTARY 代理、10000 Hz firing rate；水平覆盖 82.29%，垂直覆盖 30.0%；安装未修改 |
| 06 | 概率占据地图 | FAIL | 高度带三维交集与 stride=1 修复使聚焦观测密度提升 3.07x；历史全场覆盖率仍 22.17% |
| 07 | 30–60 m 多区域建图 | FAIL | 候选三车道在 7.071 m 处越过冻结安全边界 y=0.503269 m，立即停止；正式地图未改变 |
| 08 | 位姿图效率与 ATE | FAIL | 历史图代价 0.076693→0.064747，ATE 0.257064→0.256818 m；0.10 m 门限仍 FAIL |
| 09 | 相机 Writer 与吞吐 | FAIL | 1440×1080 真实新帧 1.367 Hz，CameraInfo 4.766 Hz，5 Hz 门限未通过 |
| 10 | 独立遮挡与动态投影 | FAIL | 场景 1 PASS，场景 2 recall 0.509 FAIL；独立动态像素对应 BLOCKED |
| 11 | RViz 与严格 TF | PASS_WITH_LIMITS | 实际 RViz 动态截图、云台姿态变化、11 刚体 TF、strict TF 零 approximate fallback |
| 12 | 综合回归与交付 | FAIL | 核心 FAIL/BLOCKED 保留；本轮没有重复 600 秒长测；最终计算资源已安全停止 |

## 2. 超时停车

三次独立测试均通过。控制器在指令年龄约 0.283 s 进入
`COMMAND_TIMEOUT_STOPPED`，最终四轮目标全零，最终 PhysX 平面速度
0.001989 / 0.000788 / 0.000466 m/s。历史 FAIL 与测试中间失败全部保留。

## 3. SLAM 实时性

221 个真实回调，总计 P95 18.061 ms、P99 20.426 ms。在线回环图优化默认
延迟到地图保存。回调间隔 P95 0.245 s。新全场轨迹的 95% 时间匹配未完成，
历史 88.45% 继续作为 FAIL。

## 4. LiDAR 代理

活动 Prim 为 40 线 ROTARY RTX 代理，实测约 9899.675 点/帧，水平覆盖率
82.29%，垂直覆盖率 30.0%。numRaysPerLine A/B 不与实际采样结构线性相关，
未修改安装角。

## 5. 占据地图

历史地图 FREE=304、OCCUPIED=40、UNKNOWN=18856，冻结区域覆盖 22.17%。
本轮修复高度带三维交集、stride=1 和 0.10 m 关键帧体素，聚焦观测密度提升
3.07 倍。全场地 90% 门禁仍 FAIL。

## 6. 多区域建图

三车道候选在 7.071 m 时越过冻结安全边界 y=0.503269 m，立即停止。正式
152 关键帧/215 边地图哈希保持不变。候选地图未晋升。

## 7. 位姿图

历史图代价 0.076693 → 0.064747，ATE 0.257064 → 0.256818 m。
ATE 0.10 m 门禁未通过。新策略将在线图优化推迟到保存，避免回环帧秒级阻塞。

## 8. 相机

1440×1080 原始真实新帧 1.367 Hz，CameraInfo 4.766 Hz；5 Hz 目标 FAIL。
GPU 约 1922 MiB、22%，非显存饱和。瓶颈主要位于大图 GPU/CPU 复制、
Writer 和 DDS 路径。

## 9. 遮挡与动态投影

场景 1：precision 1.0、recall 0.9474、leakage 0。
场景 2：precision 1.0、recall 0.5095、无 TN，跨场景泛化 FAIL。
独立动态像素对应仍 `BLOCKED`。

## 10. RViz 与 TF

实际打开 RViz 并改变云台 yaw/pitch，截图与关节反馈同步变化。11 刚体 TF
全部可查询，strict TF 的 approximate fallback 为 0。

## 11. 最终资源状态

Isaac Sim、RViz、相机监控和本工程 ROS 进程均已停止。最终 GPU 仅 Xorg
占用少量显存，项目状态 `STOPPED`。

## 12. 下一步

1. 重新规划多区域安全路径，先以 0.5 m 安全余量干运行；
2. 修复相机大图 Writer 瓶颈；
3. 继续占据地图全覆盖评价；
4. 完成独立动态投影像素对应；
5. 在安全门禁通过后执行新的 600 秒真实运动长测。
