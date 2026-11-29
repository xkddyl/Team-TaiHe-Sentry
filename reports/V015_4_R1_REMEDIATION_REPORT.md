# Team TaiHe V015.4-R1 核心代码专项整改报告

## 摘要

本轮从冻结基线 `dev/v015.4@28111f4` 建立独立分支
`fix/v015.4-core-audit`，完成第一阶段核心正确性整改和第二阶段可由
CPU 独立验证的软件工程整改。没有进入 V015.5 功能开发，没有执行新的
长距离运动，也没有把单元测试或静态检查冒充 Isaac 物理仿真验收。

总体状态：`V015_4_R1_CORE_REMEDIATION_PARTIAL_ACCEPTANCE`。

## 1. 验证结果

| 层级 | 状态 | 证据 |
| --- | --- | --- |
| 源码静态整改 | `STATIC_FIX_VERIFIED` | `BUILD_RESULT.json` |
| 纯逻辑单元测试 | `UNIT_TEST_PASS` | 40 tests，`UNIT_TEST_RESULT.json` |
| ROS 参数静态契约 | `PASS` | `SLAM_PARAMETER_AUDIT.json` |
| ROS 运行时参数快照 | `PASS` | 53 项，`ROS_PARAMETER_SNAPSHOT.json` |
| ROS 双包重新构建 | `PASS` | `sentry_slam`、`sentry_fusion` |
| 历史精确占据重建 | `BLOCKED` | 152 帧均无传感器原点 |
| Isaac 全链路物理仿真 | `NOT_TESTED` | 人工安全复核前禁止长距离运动 |
| 人工数学模型/安全复核 | `PENDING_HUMAN_REVIEW` | `HUMAN_REVIEW_REQUIRED.md` |

## 2. 第一阶段整改

### R01 参数管理

统一 Python 默认值、YAML、安装配置和运行参数。新增静态契约审计脚本和
真实 ROS 节点参数 dump。源码配置、安装配置和运行时快照均一致。

历史 3.07 倍观测密度结果原样保留。由于历史实验没有保存有效配置快照和
源码提交，不能追溯其完整参数来源，也不能用当前参数反推历史实验。

### R02 地图射线原点

在线积分使用 LiDAR stamp 时刻的机械安装平移，不再使用底盘中心平移。
历史关键帧只有在对齐的测量时刻变换可信时才进入重建。正式 152 帧数据中
没有 `sensor_origin_base`，因此不能精确恢复历史射线原点。

解析几何测试覆盖旋转后的传感器原点，历史缺失原点测试验证系统不会回退到
当前机械姿态或底盘平移。

### R03 SLAM 时间基准

轮速和 IMU 历史带时间戳保存。预测只使用 LiDAR 测量时刻附近的插值值；
超出最大间隙时拒绝帧，不再使用任意陈旧的最新位姿。重复、回拨、乱序和
Play epoch 回退路径有显式处理。

没有真实逐点时间字段，因此未实现 deskew，报告也不会宣称完成 deskew。

### R04 TF 时间戳与独立真值

TF 桥接器保留非零输入 stamp，仅对缺失 stamp 使用接收时刻 `/clock` 补齐，
并拒绝超出时钟偏差的消息。审计日志有界，Ground Truth 单独发布。

原始 Isaac 位姿产生时刻及 Ground Truth 独立时钟语义仍需运行证据和人工
复核。

### R05 安全机制

新增逐样本安全状态机，在路线执行期间检查仿真时间、通信、异常退出、
安全边界、速度、指令超时和停止证据。越界时立即发布零速度并中止。

停止管理器在活动 ROS/Isaac 存在时要求四轮目标为零和实测速度稳定窗口；
缺少证据返回失败。本轮实际执行“本无活动仿真”的幂等停止测试，返回
`STOPPED`。活动场景中的真实停车确认未执行。

### R06 地图持久化

正式地图默认拒绝直接覆盖。候选地图先写入 staging，保留旧集合的其他文件，
生成完整文件 manifest，再使用目录切换提交；注入第二次 rename 失败时旧
目录恢复成功。

加载拒绝缺失文件、哈希错误和未列入文件。新关键帧扫描格式不使用 pickle，
并验证 offset 覆盖与单调性。历史正式地图在副本中完成 152 帧安全迁移，
源正式地图全文件 SHA-256 未变化。

### R07 实验追溯

每次新实验使用唯一 run_id，保存 Git commit、源码/配置/评价脚本哈希、
参数快照、开始结束时间和独立 RESULT。失败实验也进入独立会话目录。
根目录 `latest.json` 只指向最新检查点，旧 RESULT 不覆盖。

## 3. 第二阶段整改

### R08 点云预处理

距离过滤原点改为传感器中心；地面过滤假设参数化并显式记录；自车过滤
只有在配置几何圆柱时才启用。由于未获得经批准完整机器人包络，默认状态为
`DISABLED_NO_VERIFIED_FULL_ROBOT_ENVELOPE`。

### R09 ICP 质量

保留 KDTree/SVD 基础实现，并增加对应点内点率、协方差特征值和平面条件比。
已知平移测试达到厘米级恢复；线状点云退化测试被拒绝。小 RMSE 不再单独
表示可靠定位。

### R10 地图一致性

同输入条件下，在线积分与历史关键帧重建产生相同 log-odds 和已知栅格。
实际历史链路存在额外关键帧降采样，仍必须作为不同输入解释，不能宣称严格
一致。

### R11 融合队列

图像、CameraInfo 和点云队列容量可配置。每次驱逐、队首轮换和每回调最大
处理数均有统计。失败帧移至队尾，避免永久占据队首。

### R12 图像兼容性

支持 `rgb8`、`bgr8`、`rgba8`、`bgra8`、`mono8`，正确处理 `Image.step`
行填充，拒绝短数据、step 过小和未知编码。

### R13 模块化

预处理、TF 时间桥、安全状态机、停止证据、run provenance 已形成独立
可测试边界。SLAM 节点仍是集成点，尚未进行高风险大规模拆分，状态为
部分完成。

### R14 自动化测试与 CI

本地纯逻辑测试 40 项全部通过。新增 GitHub Actions 工作流
`.github/workflows/v0154-core-audit.yml`，在 ROS 2 Jazzy 容器内执行
编译、配置审计、shell 检查和 pytest。第一次远端运行因 Ubuntu HTTP 软件源
网络超时在依赖安装步骤失败，尚未进入代码检查；该失败回执保留在
`runs/v015_4_r1_static_validation/GITHUB_CI_RUN1_FAIL.json`。工作流改为
HTTPS 软件源后第二次仍被外部网络阻塞并记录为取消。第三次改为不依赖系统
apt 的纯 Python CI，在提交 `b1b0f6d` 上、
[run 46245011216](https://github.com/xkddyl/Team-TaiHe-Sentry/actions/runs/46245011216)
全部步骤 PASS，参数审计工件也已下载核验。该结果只覆盖纯逻辑与静态检查，
不代表 Isaac 物理仿真通过。

## 4. 失败与阻塞保留

- 历史 152 帧无传感器测量原点：`BLOCKED_HISTORICAL_ORIGIN_UNAVAILABLE`。
- 历史 3.07 倍实验有效配置不可证明：`EVIDENCE_INSUFFICIENT`。
- 活动 Isaac 中的停止确认、通信中断和节点异常：`NOT_TESTED`。
- 新长距离运动：`BLOCKED_BY_HUMAN_SAFETY_REVIEW`。
- 动态像素真值、真实硬件标定、学生贡献与答辩：继续 `BLOCKED/PENDING`。

## 5. 人工复核

坐标变换、SLAM 时间模型、Ground Truth 时间语义、ICP 退化、占据模型、
控制安全和科研实验设计均保持 `PENDING_HUMAN_REVIEW`。AI 未填写导师签字，
也未宣布真实机器人部署获批。

## 6. 复现命令

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 -m pytest -q
python3 scripts/audit_slam_parameters.py \
  --output manifests/SLAM_PARAMETER_AUDIT.json
./scripts/capture_runtime_parameters.sh
cd ros2_ws && colcon build --symlink-install
```

## 7. 结论

本轮完成了核心代码的正确性修复、自动化证据和可回退的持久化保护。由于
人工安全门禁和历史原点数据缺失，不能把本轮描述为完整 V015.4 稳定版或
完整物理仿真通过。整改分支不得在未复核情况下自动合并到 `main`。

## 8. GitHub 检查点

- 仓库：`https://github.com/xkddyl/Team-TaiHe-Sentry`
- 分支：`fix/v015.4-core-audit`
- 已测试源码/证据提交：`b1b0f6dba02425d6647235541171c83c11bd4204`
- CI：`PASS`，仅限静态检查与纯逻辑
- CI：`https://github.com/xkddyl/Team-TaiHe-Sentry/actions/runs/46245011216`
- 未修改 `main` 和 `dev/v015.4`。
- 未创建稳定版本标签。
