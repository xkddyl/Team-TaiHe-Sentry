# 2026-12-06 原 Sentry 持续工程整改报告

本轮结论：`PARTIAL_COMPLETION`。已完成可离线复现的软件整改和原双包构建；现有 Isaac 会话连接、完整场景可移植性、实装标定与人工审批仍未完成。没有开展自主控制、目标跟踪瞄准、发射控制或实车运动。

## 一、实际开发基线

唯一远端为 `https://github.com/xkddyl/Team-TaiHe-Sentry.git`。入口目录原先仅有受保护占位目录，不是有效Git仓库。实际原工作树位于：

`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3`

原分支 `fix/v016-r4-foundation-contract`，起始提交 `e2597d7c3e300137267b28c2f182d85ebce732af`，工作树干净。通过 `git clone --no-hardlinks` 在 `Taihe-sentry/sentry` 恢复完整历史并隔离对象库，开发分支为 `fix/v016-night-reliability-20261206`。原工作树未修改。

Git网络访问被本地代理连接阻断，随后用GitHub连接器真实查询远端分支，六个分支均与用户给定SHA一致。基线关系与查询结果见 `baseline_identity.json`、`remote_branches.json`。没有push、合并main、修改标签或发布版本。

最终生产代码提交：`7816a81db835fb408aa8a05c7f6c76a7833b5292`。最终文档提交可由 `git rev-parse HEAD` 或仓库外 `DELIVERY.json` 取得；避免在提交自身内容中制造循环SHA。交付时工作树状态见 `DELIVERY.json`。

## 二、实际修复

| 问题与根因 | 生产修改 | 修复前后证据 |
| --- | --- | --- |
| 停车证据把负速度模长/负年龄视为满足上限 | `tools/motion_stop_guard.py` 拒绝非法负值；保留重复、倒序、NaN/Inf、稀疏反馈负例 | `stop_red.*` 失败，`stop_green_ros_env.*` 16项通过；仅软件证据，不是物理停车 |
| 追溯函数把缺失文件、空目录/空输入集静默变为空清单 | `tools/run_provenance.py` 在创建run前拒绝缺失必需输入 | `provenance_red.*` 3失败，`provenance_green.*` 5通过 |
| 状态脚本只用topic集合决定RUNNING，节点/模式检查未参与判定 | `CHECK_V015_3_STATUS.sh` 纳入桥接、预处理、SLAM、Fusion、同步监视等所需节点；mapping相机违规或查询未知均不健康 | `status_red.*`、`review/status_before.txt`及后续13场景回归 |
| staging绝对机器人链接在目录提升后失效；失败交换被误当回滚；同根提升可移走目标 | `scripts/fetch_remote_assets.sh` 使用根内相对链接；`promote_asset_staging.py` 只回滚已完成交换，拒绝同根 | `assets/pre_fix.txt`、`identical_roots_pre_fix.txt`、`post_fix_final.txt`，19项资产/依赖专项通过 |
| 环境检查未发现真实toolchain，发现标准安装后仍只检查pip入口 | `capture_environment_snapshot.py` 复用发现逻辑并返回实际可执行文件；CHECK_ENVIRONMENT/BOOTSTRAP复用 | `assets/discovery_pre_fix.txt`，本机pre-bootstrap及完整检查后续退出0 |
| 图像零step/错误长度被隐式修正，坏帧晚到处理阶段抛异常 | `fusion_node.py` 严格验证尺寸、encoding、step和height×step；入队前诊断拒绝；合法padding保留 | `code/image_red.*` 7失败；后续真实Image对象专项及安装回归通过 |
| 清单schema异常可抛TypeError，嵌套同名清单漏查；加载地图先覆盖状态后才发现坏文件 | `slam_node.py` 拒绝非法清单；完整解码/校验后提交候选，重建失败恢复旧代际；拒绝缺文件、坏shape、非有限值、数量不符、图边越界；发布失败明确报告已加载但发布失败 | `code/map_red.*` 4失败、`load_red.*` 6失败、`load_extra_red.*` 3失败；相关专项及安装回归通过 |
| launch和资源索引依赖只靠传递安装 | 两包`package.xml`声明直接launch/launch_ros依赖，SLAM声明ament_index_python | 本轮双包重建和安装后的两份launch解析通过 |
| 参数快照把FastDDS原生日志混入YAML，实际采集触发ReaderError | `scripts/capture_runtime_parameters.sh` 分离Python参数输出与原生stdout/stderr；保留失败阶段/退出码和节点日志 | 原失败 `runtime_parameters.*`；后续结果见 `runtime_parameters_verified.*` |
| 点云格式与原数据保护 | 既有preprocess.py共享XYZ读取函数按row_step/point_step和字节序读取，三个入口诊断拒绝坏布局；保留输入buffer/stamp并统计非有限值 | `cloud/`原始失败及专项回归；最终安装回归 |
| 迁移脚本无差别重写历史回执/受信资产 | RELOCATE_PROJECT.sh使用浅层活动资源白名单，拒绝链接输出，原子替换避免写穿硬链接；冻结回执/资产/构建产物不再进入替换范围 | `relocation/`原始失败和专项回归 |

这些修改修复输入、失败传播、状态与持久化的具体问题，没有替换既有SLAM/Fusion算法或另建机器人框架。逐项历史复核见 `HISTORICAL_REASSESSMENT.json`（C01–C13、R4-01–15、F01–F18）。找到的F01–F14属于另一V017实现，其NOT_APPLICABLE仅针对该实现；F15–F18未找到原文，不能捏造关闭。

## 三、构建、测试与资产证据

最终生产代码 `7816a81db835fb408aa8a05c7f6c76a7833b5292`：双包 `sentry_slam`、`sentry_fusion` 构建成功。最终测试 **165 passed，0 failed，0 error，0 skipped**。测试使用 `-o pythonpath=` 关闭仓库pytest源码优先路径，两个模块实际来自本轮隔离安装目录并验证字节一致。

本轮较早的 `75a83bd` 检查点有双包构建和133项安装测试通过；随后发现参数快照、点云和迁移问题，因此该结果保留为阶段证据，不冒充最终代码结果。最早 `baseline_tests.*` 在并行工作树修改期间执行，包含新资产负例，不能作为纯净起点的87项复测。其2失败/80通过/8错误及后续纠正日志均保留。ROS节点最初错误是默认 `~/.ros` 不可写，设置本轮 `ROS_LOG_DIR` 后节点回归通过。

两个独立ROS进程在domain173收到合成消息：`dds/RESULT.json`；这是当前执行环境的跨进程传输证据，不能证明宿主Isaac连接。DDS原生UDP权限错误仍留在日志，不能把可能依赖共享内存的本机成功推广为跨主机网络通过。离线ROS故障注入8项检查通过，未发出实机运动指令。

资产从原授权目录复制42文件、63,927,299字节，逐文件来源/哈希见 `assets/local_copy_receipt.json`。10项受信清单通过，原根外链接问题在隔离布局中修复。72项文本USD引用中4项仍指向宿主绝对路径，见 `assets/recovered_references.json`。没有修改受信源字节或伪造清单摘要，二进制USD完整组合与当前GUI场景尚未验证。

原release缓存5个归档全部哈希不符，第6个缺失；机器人归档列目录也报截断。受信机器人提交 `ea9258e` 不在本地资产Git对象库内。精确文件名、预期/实际SHA与来源见 `assets/cache_inventory.json`、`original_inventory.json`。恢复需正确发布归档/固定资产提交，以及可追溯的衍生路径迁移方案，不能放宽校验。

正式地图17文件按冻结 `FORMAL_MAP_BEFORE.sha256` 原样复制并复核，未重建或覆盖原图。URDF与仿真标定清单见 `model_calibration_inventory.json`；sim-v001明确不是实装标定。独立复算150帧ATE为 `0.2570635057 → 0.2568176743 m`，仍未满足0.10m门限；221帧处理P95复算为18.060889ms。152个正式关键帧全部缺传感器原点，不能重建历史采集时几何。88.45%匹配、22.17%覆盖、1.367Hz相机新帧率保留历史失败，未以不同工况替换。

## 四、Isaac现场

连接结果 `BLOCKED`，未达到 `ISAAC_CONNECTED` 或 `ISAAC_SENSOR_VERIFIED`。实际宿主PID、stage、timeline、ROS domain及实时传感器发布源均未读到，不能填写旧PID 30940。

已找到 `/home/xkddyl/RoboMaster/isaacsim-skill-source/skills/isaac-sim-remote/SKILL.md`，集合实际42个技能，源码提交 `18c07bfa5d4163c9b2a513b1b4edb0c9c6daefc6`。它支持通过已有python_server访问GUI；技能未给出明确版本矩阵。现场安装为6.0.1-rc.7，Python Server 1.3.1。当前执行沙箱隔离宿主PID并在socket创建阶段返回EPERM；这是权限阻塞，不是Isaac未安装或扩展未启动。

最新Kit日志曾记录localhost:8226监听，ROS Bridge也曾启动后关闭并报加载问题。日志不是实时会话查询，不据此认定当前状态。没有启动SimulationApp/第二实例、改变stage/timeline/鉴权/监听地址，也没有停止未知进程。原始证据 `isaac/`。

## 五、未完成与人工审核

- 宿主loopback/PID访问权限缺失：已有真实连接失败回执，需具备该权限的执行上下文只读连接现有实例。不得关闭鉴权或重启用户现场来替代。
- 完整场景根内依赖尚未闭合；4个绝对USD引用、受信资产提交不可用与损坏缓存均已准确记录。完整传感器、CameraInfo、TF、QoS、频率和发布源观察为NOT_TESTED。
- 历史rosbag/逐帧机械状态不可用；不能用当前TF补猜历史原点。重复结构ICP全局正确性、历史覆盖与时间匹配失败没有解决。
- RobotStack指定路径在本机不存在，未找到可核对的该项目clock回执；未复用其代码或把其结果用于Sentry验收。
- 机械轴向、实装外参、真实采集时刻、物理停车、负责人签署、学生独立答辩及实机安全审批继续PENDING_HUMAN_REVIEW。门禁实际退出非0，未伪造签名。
- ffmpeg仍缺失；视频编解码不在本轮通过范围。跨设备恢复NOT_TESTED。

## 六、工程恢复与续跑

工作目录：`/home/xkddyl/RoboMaster/Taihe-sentry/sentry`。所有本轮证据相对根为 `runs/night_20261206/`；新目录中的 `ARTIFACT_MANIFEST.json` 与 `SHA256SUMS` 固定本轮文件，不重写历史回执清单。Git bundle保存在上一层，见 `DELIVERY.json`。

复现命令见 `project_memory/NEXT_ACTION.md`，包括隔离构建、安装路径pytest、参数快照及现有资产检查。`ros2_ws/install`是仅本机使用的链接，指向本轮隔离安装目录；可按NEXT_ACTION重建恢复。Git bundle包含源码和证据，不包含私有CAD/外部资产、构建产物或凭据。

下一步首先取得宿主只读会话访问后确认PID/stage/timeline和扩展，再调查Bridge实际错误与原场景传感器；资产衍生路径迁移仍需保留源哈希。不得把本轮软件单测解释为全工程通过、实机部署批准或稳定版本。

## 七、评价

相比起点，工程现在能明确拒绝更多非法输入与缺失证据，避免资产提升及地图加载失败污染有效数据，运行状态不再忽略关键节点，并有真实安装产物回归、地图字节校验和独立历史复算。尚未改善或证明的物理性能与仿真传感器能力均保持未完成状态。
