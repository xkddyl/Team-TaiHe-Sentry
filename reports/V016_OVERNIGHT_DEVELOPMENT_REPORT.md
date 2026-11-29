# Team TaiHe V016 夜间工程开发报告

## 摘要

本轮从 R2 远程检查点
`642942376903ef2b5693aefc1ab1c3673605400e` 建立
`fix/v015.4-r3-remediation`。恢复时工作树干净，没有发现本地未提交的
R3-01–R3-07 成果，也没有覆盖任何历史版本。

本轮完成工程盘点、文献/参考工程版本审计、R3/N22–N28 的软件基础设施
整改、V016 架构设计和自动化门禁。实际状态为：

`PARTIAL_COMPLETION`

这不是导师验收，不是实车部署批准，也不是完整 V016 自主运行栈。

## 1. 实际基线

| 项目 | 实际值 |
| --- | --- |
| 主仓库 | `https://github.com/xkddyl/Team-TaiHe-Sentry` |
| 起始分支 | `fix/v015.4-r2-validation` |
| 起始提交 | `642942376903ef2b5693aefc1ab1c3673605400e` |
| 开发分支 | `fix/v015.4-r3-remediation` |
| 已验证源码提交 | `a9c0627bca82b278ae5e414efac6958b768ee463` |
| OS | Ubuntu 24.04.5 |
| ROS | Jazzy |
| Isaac Sim | 6.0.1 |
| Python | 3.12.3 |
| GPU | RTX 4060 Laptop 8188 MiB |

环境的机器可读快照：
`runs/v016_overnight/ENVIRONMENT_SNAPSHOT.json`。

## 2. 参考工程研究

### 北京理工大学追梦战队

- URL：`https://github.com/Walker152/navi_minco_bit`
- Commit：`8288b7520ecb635bb27f16b0d49e3cf304f37a72`
- License：Apache-2.0
- ROS：Humble，仿真：Ignition Gazebo。

研究了 Point-LIO、ROGMap、MINCO planner/controller、行为树、通信与仿真
适配层的职责边界。采用其“算法核心与仿真适配解耦、地图进程内查询、
分阶段性能统计”的设计原则，没有复制源码。

### 深圳北理莫斯科大学北极熊战队

- URL：`https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav`
- Commit：`8b23e297279a1eebba2f7a72659f2cd9e25c8c22`
- License：Apache-2.0
- 7 个 submodule commit 已固定。

研究了 reality/simulation 参数分层、namespace、TF 所有权、Docker/CI、
外部先验地图管理和 lidar frame 到 chassis frame 的显式适配。未更改本队 ROS
发行版，也未复制导航栈。

### 西北工业大学 WMJ 战队

- URL：`https://github.com/Awaker1/ISAAC-RM`
- Commit：`9c70d1cc1fdd6eb71db53ade13172d1b5790a778`
- License：GPL-3.0
- GitHub 实际内容：仅 `README.md` 和 `LICENSE`。

公开仓库不包含可复现的 Isaac 实现源码，实现主要链接到外部飞书文档。
因此仅进行概念阅读，没有导入或复制任何代码、模型或 USD。

## 3. R3 闭环结果

| 项目 | 状态 | 说明 |
| --- | --- | --- |
| R3-01 坐标契约与机械轴 | `BLOCKED_PENDING_HUMAN_REVIEW` | base_link 到 SLAM 平面帧仍未批准 |
| R3-02 时间与 epoch | `PASS_WITH_LIMITS` | 消息级回拨/重复/时间断裂测试通过；采集时刻未测 |
| R3-03 安全与停止 | `PASS_WITH_LIMITS` | 离线故障注入通过；真实停车未测 |
| R3-04 地图事务 | `PASS_WITH_LIMITS` | 原子交换、损坏、manifest 和保存/加载通过 |
| R3-05 历史配准与退化 | `OPEN_NOT_VERIFIED` | 重复结构仍可能具有相同 RMSE |
| R3-06 评价与实验隔离 | `PASS_WITH_LIMITS` | run_id、参数快照和冻结门限保留 |
| R3-07 图像、通信、依赖与恢复 | `PASS_WITH_LIMITS` | 资产锁、依赖锁和恢复门禁加强；ffmpeg 缺失 |
| R3-08 人工评审 | `PENDING_HUMAN_REVIEW` | 必须由人工完成 |

N22–N28 的逐项证据在
`runs/v016_overnight/R3_CLOSURE_MATRIX.json`。

## 4. 本轮实际代码修改

- 安全状态机显式拒绝 NaN/Inf、时间断裂和非有限 watchdog 时间。
- 资产验证改为以 `V016_ASSET_MANIFEST.json` 为准，任何缺失、尺寸或哈希
  错误都返回非零；恢复流程因此 fail closed。
- 辅助资产固定 robot asset commit、field tag/commit 和 project handoff
  release。
- 新增统一依赖锁、package.xml Python 依赖和依赖层级检查。
- `SETUP_ENVIRONMENT.sh` 明确区分 apt、ROS、workspace 和 Isaac 层。
- 新增人工发布门禁，默认阻止未签署发布；开发检查点必须显式使用
  `--development`。
- 运行参数快照覆盖源码默认值、YAML 和完整运行时参数集合。
- 新增 V016 配置契约和对应验证器。

## 5. 实际测试

本地测试：67 passed，0 failed/error/skipped。

覆盖：

- 安全 NaN/Inf、时间断裂、轨迹静默、通信中断、异常退出；
- 停止四轮 target/actual、Ground Truth/PhysX 陈旧数据；
- 资产 manifest 缺失、篡改和非零退出；
- 人工评审门禁 release/development 两种语义；
- Python 依赖锁和 ROS package 依赖声明；
- V016 配置拒绝 Ground Truth 输入和原电脑绝对路径；
- R2 原有 ROS 消息、地图事务、ICP、TF、图像和 run provenance 回归。

额外 DDS 冒烟测试在隔离 domain 191 使用 RELIABLE ROS 2
发布/订阅完成一轮实际消息传输，结果为 `DDS_TEST_PASS`。该测试仅证明
本机 DDS 链路，不证明 Isaac 传感器通信。

运行：

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 -m pytest -q
```

远程 GitHub Actions 的最终源码验证运行：

- URL：`https://github.com/xkddyl/Team-TaiHe-Sentry/actions/runs/46279923127`
- 提交：`a9c0627bca82b278ae5e414efac6958b768ee463`
- 结果：`PASS`
- 作业：`pure-logic`、`ros-message-contract`
- 范围：纯 Python 静态/逻辑测试、ROS 消息测试和隔离 DDS 冒烟；不包含
  Isaac Sim、物理运动、硬件标定或跨设备恢复。

首次 CI 运行 `46279783322` 因新增依赖测试尚未纳入 Git 而失败；失败回执
`runs/v016_overnight/GITHUB_CI_RUN1_FAIL.json` 被保留。修复提交
`a9c0627` 的第二次运行通过，回执为
`runs/v016_overnight/GITHUB_CI_RUN2_PASS.json`。

最终文档/检查点提交 `5e69961194b0d577504b42e38916a36ef804f6f0`
的远程运行 `46280278630` 同样通过，回执为
`runs/v016_overnight/GITHUB_CI_FINAL_DOCS_PASS.json`。

## 6. 未执行或阻断

- base_link 到 SLAM 平面帧未批准。
- 历史 152 帧仍无逐帧 rosbag、TF 和机械状态。
- 未执行 Isaac 运动、真实停车或跨设备恢复。
- 没有外部真实硬件标定。
- `ffmpeg` 不在 PATH，视频生成/编码验收无法进行。
- 不具备人工答辩和导师签字，发布门禁保持 BLOCKED。

## 7. 结论

V016 基础设施已完成可独立审计的第一阶段。架构方向已明确，但核心坐标、
历史配准、真实仿真安全与人工验收仍不能关闭。任何 `main` 合并、正式发布、
长期运动或实车部署都必须等待后续人工复核。
