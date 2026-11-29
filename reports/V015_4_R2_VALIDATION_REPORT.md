# Team TaiHe V015.4-R2 独立复核与集成验证报告

## 摘要

R2 从 R1 远程提交 `7c8c33a` 建立独立分支
`fix/v015.4-r2-validation`，没有修改原始审计基线和 R1 历史回执。

本轮完成了独立源码复审、真实 ROS 消息级测试、地图故障注入、离线安全
故障注入、确定性基线对照、构建和参数快照。结论不是笼统 PASS：

`V015_4_R2_VALIDATION_PARTIAL_COORDINATE_BLOCKED`

## 1. 实际验证结果

| 项目 | 结果 | 证据 |
| --- | --- | --- |
| 本地 pytest | 59 passed，0 failed/error/skipped | `runs/v015_4_r2_validation/TEST_RESULT.json` |
| ROS 包构建 | 2 packages PASS | `runs/v015_4_r2_validation/BUILD_RESULT.json` |
| 运行时参数快照 | PASS，56 项 | `manifests/ROS_PARAMETER_SNAPSHOT.json` |
| ROS 消息冒烟 | PASS | `runs/v015_4_r2_validation/ROS_MESSAGE_SMOKE.txt` |
| 离线 ROS 安全故障注入 | PASS | `runs/v015_4_r2_validation/R2_ROS_FAULT_INJECTION.json` |
| 坐标契约 | FAIL/BLOCKED | `COORDINATE_CONTRACT_AUDIT.json` |
| 原始 vs R1 同输入占据对照 | 输出一致 | `COMPARISON_RESULT.json` |
| 正式地图全文件哈希 | PASS/未变 | `FORMAL_MAP_HASH_CHECK.txt` |
| Isaac/物理运动 | NOT_TESTED | 人工安全审核前禁止 |

## 2. 独立发现

### 2.1 C01/C04 不能关闭

真实姿态四元数证明物理底盘上方向接近局部 `-Y`。预处理确实按该轴过滤地面，
但 SLAM 继续把 base-frame 点按 Z-up X-Y 平面位姿直接变换。解析形式：

```text
当前:   p_world = Rz(yaw) * p_base + t
物理:   p_world = Rz(yaw) * R_slam_from_base * p_base + t
```

候选 `R_slam_from_base` 应把局部 `-Y` 映射到世界 `+Z`，但方向和符号必须由
机械、TF 与人工数学复核确认。因此 Ray endpoint、占据高度带、正式地图
几何一致性仍不能宣称正确。

### 2.2 历史数据不可恢复

152 个正式关键帧均没有采集时 `sensor_origin_base`。本仓库没有对应
rosbag2、逐帧 TF 或机械状态。状态为
`BLOCKED_HISTORICAL_ACQUISITION_EVIDENCE_UNAVAILABLE`。

## 3. R2 代码修复

### 参数

R1 遗漏的 `profile_enabled` 运行时默认值已改为 false。参数审计扩展到全部
55 个静态源码默认值，并且运行时 dump 的 56 项与安装 YAML 一致。

### 时间

补充 IMU 时间回拨时 yaw、history 和 offset 重置。实际 ROS Odometry/IMU
消息回调测试覆盖重复、回拨和状态清理。

### 图像

R1 解析器虽返回 mono8，但 Fusion 消费者直接访问第三通道，会在 mono8 上崩溃。
R2 增加 BGR 规范化，覆盖 mono8、RGB、RGBA、BGRA、行填充和非法长度。

### ICP

新增法向可观测比 `λ3/λ1`，共面点云现在被拒绝。已知平移测试容差由 0.015 m
收紧为 1e-6 m，因为实际误差约 1.8e-16 m。

### 安全

R1 的安全状态机只在新的 truth 样本到来时执行。R2 增加 wall-clock
watchdog，轨迹完全停止时也会触发 `TRAJECTORY_STREAM_STALE`。停止确认
现在必须同时具有：

- 四轮 target 和 actual；
- Ground Truth 与 PhysX 速度；
- 足够新的控制状态和 PhysX 时间戳；
- 足够的停止稳定时间。

离线 ROS 消息故障注入验证了正常停车、陈旧状态、陈旧 PhysX、轨迹静默、
指令超时、通信失败和异常退出。

### 地图

R1 的“旧目录改名 -> 新目录改名”存在两步之间异常退出导致目标目录缺失的
窗口。R2 使用同文件系统 `renameat2(RENAME_EXCHANGE)`：

- 交换前目标为完整旧地图。
- 交换后目标为完整新地图。
- staging 保留旧地图，便于清理或恢复。
- 不存在逐文件新旧混用。

验证包括正常保存/加载、损坏文件、哈希错误、非法 manifest、越界路径、
正式地图写保护、legacy 扫描迁移、交换失败和交换成功后子进程立即退出。

## 4. 确定性对照

对原始 `28111f4` 与 R1 `7c8c33a` 使用同一 5000 点输入和同一参数：

- observed cells：13139
- occupied cells：335
- free cells：12576
- log-odds/observed 数组完全一致
- 输出 SHA-256 一致
- 短时 wall-time 比约 0.995

该结果只说明这一合成占据积分路径没有算法差异，不能解释为全场地建图
或整体性能提升。

## 5. C01-C13 结论

| ID | R2 状态 | 是否关闭 |
| --- | --- | --- |
| AUDIT-C01 | `FAIL_COORDINATE_FRAME_MISMATCH_BLOCKED` | 否 |
| AUDIT-C02 | `PASS` | 是 |
| AUDIT-C03 | `PASS_WITH_LIMITS` | 代码关闭，物理运行未测 |
| AUDIT-C04 | `BLOCKED` | 否 |
| AUDIT-C05 | `PASS_WITH_LIMITS` | 局部关闭，重复结构未解决 |
| AUDIT-C06 | `PASS_WITH_LIMITS` | 同输入关闭，新同源采集未测 |
| AUDIT-C07 | `PASS_WITH_LIMITS` | 桥接逻辑关闭，采集时刻证明缺失 |
| AUDIT-C08 | `PASS_WITH_LIMITS` | 有界队列关闭，真实积压未测 |
| AUDIT-C09 | `PASS_WITH_LIMITS` | 8-bit 消息路径关闭，完整相机运行未测 |
| AUDIT-C10 | `PASS_WITH_LIMITS` | 离线安全关闭，物理故障注入未测 |
| AUDIT-C11 | `PASS_WITH_LIMITS` | 离线停车证据关闭，真实停车未测 |
| AUDIT-C12 | `PASS_WITH_LIMITS` | 代码与故障路径关闭，正式迁移待批准 |
| AUDIT-C13 | `PASS_WITH_LIMITS` | 追溯机制关闭，新实验未运行 |

## 6. CI 覆盖

R2 的本地测试包含实际 ROS 消息回调，不等于 Isaac 仿真。GitHub Actions
分为两个无 GPU 作业：

1. 纯 Python 静态、参数、安全、坐标和 provenance 测试。
2. ROS 2 Jazzy 基础容器中的实际 ROS 消息冒烟。

第一次 CI 发现坐标审计依赖未进入 Git 的历史回执；第二次发现仍依赖被忽略的
正式地图目录，同时 ROS 容器未 source 环境。两次失败均已保留。第三次在提交
`7dec314` 上，纯 Python 作业和 ROS 消息作业全部 PASS，参数审计工件已下载
核验：

- `runs/v015_4_r2_validation/GITHUB_CI_R2_RUN1_FAIL.json`
- `runs/v015_4_r2_validation/GITHUB_CI_R2_RUN2_FAIL.json`
- `runs/v015_4_r2_validation/GITHUB_CI_R2_RUN3_PASS.json`
- `runs/v015_4_r2_validation/GITHUB_CI_ARTIFACT_CHECK.json`

## 7. 未完成与阻塞

- base->SLAM 坐标轴变换。
- 历史 152 帧采集时传感器原点与 TF 恢复。
- 真实采集时刻与 Ground Truth 独立时钟证明。
- 重复结构、错误回环和全局 ICP 正确性。
- Isaac 内安全故障、真实停车和长距离运动。
- 真实硬件标定。
- 学生答辩、贡献评价和导师签字。

以上均保持 `BLOCKED` 或 `PENDING_HUMAN_REVIEW`，不得用本地单测替代。

## 8. 复现

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 -m pytest -q
cd ros2_ws && colcon build --symlink-install
```

```bash
python3 tools/audit_coordinate_contract.py \
  --output runs/v015_4_r2_validation/COORDINATE_CONTRACT_AUDIT.json
python3 tools/run_r2_ros_fault_injection.py
```
