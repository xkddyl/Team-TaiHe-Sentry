# Team TaiHe V015.4-R1 核心代码审计

## 1. 基线与范围

- 仓库：`https://github.com/xkddyl/Team-TaiHe-Sentry`
- 审计基线：`dev/v015.4@28111f41dc6aa8cfade3832e3653c2dcae45a761`
- 整改分支：`fix/v015.4-core-audit`
- 本轮目标是核心正确性整改，不进入 V015.5、自主导航、强化学习或攻击/瞄准/发射控制。
- 本轮没有执行新的长距离物理运动，也没有把离线或单元测试描述为完整物理仿真通过。

## 2. 证据分层

| 层级 | 含义 |
| --- | --- |
| `STATIC_FIX_VERIFIED` | 源码、配置或构建产物已按整改要求修改并检查 |
| `UNIT_TEST_PASS` | 使用解析几何、异常输入或故障注入的纯逻辑测试通过 |
| `SIMULATION_TEST_PASS` | 在 Isaac/ROS 运行链路中实际执行并通过 |
| `BLOCKED` | 缺少必要数据、授权或安全前置条件 |
| `PENDING_HUMAN_REVIEW` | 数学模型、安全策略或科研结论等待人工复核 |
| `NOT_TESTED` | 本轮没有执行对应运行测试 |

## 3. 审计问题逐项核查

### AUDIT-C01：占据地图射线原点错误

基线源码确认占据积分使用 SLAM/base 位姿平移，而不是 LiDAR 机械安装平移。整改后在线积分在 LiDAR stamp 时刻查询 `base_link <- mid360_link`，将传感器原点转换到地图坐标。新关键帧保存 `sensor_origin_base` 和 `sensor_origin_quality`。

历史正式地图 152 个关键帧均不含该字段。因此历史重建明确跳过失控原点帧，不能使用当前机械姿态补猜。精确历史重建状态为 `BLOCKED_HISTORICAL_ORIGIN_UNAVAILABLE`，等待人工复核。

证据：`runs/v015_4_r1_static_validation/HISTORICAL_ORIGIN_AUDIT.json`。

### AUDIT-C02：配置文件与代码默认参数不一致

确认历史存在 YAML/Python 默认值漂移。已统一关键参数，并新增 `pose_graph_optimize_online=false`、`minimum_overwrite_keyframes=20`、ICP 质量门限和地图保护策略。静态参数审计 PASS；真实 ROS 节点参数快照 53 项一致，安装配置 SHA-256 与源码配置一致。

历史 3.07 倍观测密度实验没有保存有效配置快照和源码提交，原 `RESULT.json` 不修改，证据等级保持“历史有效配置不足”。

证据：`manifests/SLAM_PARAMETER_AUDIT.json`、`manifests/ROS_PARAMETER_SNAPSHOT.json`、`runs/v015_4_r1_static_validation/HISTORICAL_3P07_PROVENANCE_AUDIT.json`。

### AUDIT-C03：SLAM 前端时间同步机制不完整

基线预测直接使用最新轮速位姿，没有验证它是否覆盖 LiDAR 测量时刻。整改后保留带 stamp 的 odom/IMU 有界历史，只允许有界插值或门限内最近值；超间隙直接拒绝该帧。重复、回拨和 Play epoch 回退有显式计数或状态重置。

没有逐点时间字段，因此仍不执行也不宣称逐点 deskew。

### AUDIT-C04：点云预处理存在未实现功能与固定几何假设

基线 `inside_robot` 为零数组，地面滤除固定假设 +Y 方向，距离使用变换后的点范数。整改后距离相对传感器中心计算，地面轴与阈值显式化，自车过滤状态明确为禁用或几何圆柱。因为缺少经批准完整机器人包络，默认禁用完整自车过滤。地面轴仍为代码约定 `-Y` 朝上，等待机械几何人工复核。

### AUDIT-C05：ICP 几何退化及可靠性判断不足

基线主要依据 RMSE 和对应点数。整改后增加内点率门限、源点协方差特征值和平面条件比，并在前端失败时退回预测。新增已知平移测试和线状退化测试。重复结构证明和全局位姿正确性仍明确为 `NOT_AVAILABLE`。`icp_correction_trust=0.05` 未被本轮数据证明。

### AUDIT-C06：在线建图与历史重建数据语义不一致

在线图使用当前过滤扫描，历史关键帧使用过滤后再次降采样的扫描，二者输入不同。整改新增安全 `keyframe_scans_v2.npz` 连续数组格式，并用同输入单元测试验证在线积分和历史重建程序一致。该测试不能代替新采集链路的同源比较。

### AUDIT-C07：TF 时间戳重写及 Ground Truth 时间语义风险

基线将 TF stamp 全部改写为最新 `/clock` 并强制递增 1 ns。整改只补齐缺失 stamp，非零输入 stamp 保留，超时钟偏差消息拒绝，并记录有限 JSONL 审计。Ground Truth 原始 TF 保留独立发布，附加 `RESTAMPED_MISSING_AT_RECEIPT` 或 `PRESERVED_INPUT_STAMP` 质量状态。

Isaac 原始 TF 产生时刻和 Ground Truth 独立时钟仍需运行审计，状态 `PENDING_HUMAN_REVIEW`。

### AUDIT-C08：融合队列积压及队首阻塞风险

队列长度已参数化，驱逐和队首轮换有统计，每个回调默认最多处理一帧；处理失败帧移至队尾，不再阻塞后续帧。纯逻辑测试验证有界驱逐计数。完整 Fusion 积压注入本轮 `NOT_TESTED`。

### AUDIT-C09：图像解析未完整支持 Image.step

`image_array()` 现检查 `width × channels`、`step`、`height × step` 和数据长度，支持行填充与 `mono8`，拒绝短数据和未知编码。非 8-bit 编码策略仍未扩展到整条融合链路。

### AUDIT-C10：运动安全监控属于阶段后检查

基线仅在整段路线结束后检查走廊。整改新增逐样本安全状态机，并在路线采样回调中检查时间推进、通信、异常退出、速度、边界和停止确认。违规立即发送零速度并抛出中止。本轮未执行运动仿真，等待人工安全复核。

### AUDIT-C11：停止脚本未强制确认实际停车

管理器现在会发送零速度，并在活动 ROS 存在时要求四轮目标为零且实测平面速度稳定低于门限。没有停止证据时记录失败并返回非零，不把进程被杀误判成实际停车。

本轮实际执行了无活动计算的重复停止测试，返回 `STOPPED`。活动 Isaac 中的停止确认未执行，状态 `NOT_TESTED`。

另一个负向测试在无 Ground Truth、控制状态和 PhysX 速度证据时输出
`FAIL / NO_STOP_EVIDENCE` 并返回非零，证明缺失证据不会被解释为停车成功。

证据：`runs/v015_4_r1_static_validation/STOP_RECEIPT.json`、
`runs/v015_4_r1_static_validation/STOP_CONFIRMATION_NO_TOPICS.json`。

### AUDIT-C12：正式地图写入及反序列化保护不足

正式地图路径默认拒绝覆盖，候选地图必须配置为其他目录。保存流程先在 staging 目录复制旧集合、写入新产品、生成完整文件 manifest，再通过目录级备份/切换提交；失败执行回滚。加载拒绝 manifest 缺失项、哈希不符和未列入文件，关键帧扫描使用 `allow_pickle=False` 并校验 offset。

历史正式地图仍在工作副本中验证安全迁移：152 个关键帧、24336 点、manifest PASS。源正式地图未修改，其全文件 SHA-256 已保存。

### AUDIT-C13：实验数据及候选地图存在覆盖风险

新实验使用 UTC 时间与随机后缀形成唯一 `run_id`，保存 Git commit、源码/配置/评价脚本哈希、参数快照、开始结束时间和独立 `RESULT.json`。根目录只写 `latest.json` 指针，不覆盖历史 `RESULT.json`。本轮没有启动新实验，因此只有机制单元测试，没有新运行回执。

## 4. 现有测试覆盖

- 配置静态契约。
- ROS 参数运行快照。
- 时间插值、乱序、重复、回拨和超间隙。
- TF stamp 保留、缺失补齐和超偏差拒绝。
- 图像 step、短数据、mono8 和未知编码。
- 有界队列驱逐。
- 占据高度带、传感器旋转平移、历史缺失原点。
- 同输入在线/历史占据一致性。
- ICP 已知平移、内点率和退化几何。
- 地图 manifest、额外文件、事务回滚、正式地图写保护和扫描 offset。
- 运动安全状态机的越界、速度、超时、通信与异常退出。
- 停止确认的四轮目标、稳定窗口和缺失证据。
- run_id 唯一性与结果不可覆盖。

JUnit：`runs/v015_4_r1_static_validation/pytest.xml`，40 tests，0 failures，0 errors。

GitHub Actions 第一次运行在依赖安装步骤因 Ubuntu HTTP 软件源网络超时失败，
未进入代码检查。该失败保留在
`runs/v015_4_r1_static_validation/GITHUB_CI_RUN1_FAIL.json`。第二次 HTTPS
重试仍受外部软件源阻塞，保存为
`GITHUB_CI_RUN2_CANCELLED.json` 后改为不依赖系统 apt 的纯 Python CI。

第三次运行 `46245011216` 在提交 `b1b0f6d` 上 PASS，静态检查、纯逻辑测试和
参数审计工件上传均成功。回执：
`runs/v015_4_r1_static_validation/GITHUB_CI_RUN3_PASS.json`、
`GITHUB_CI_ARTIFACT_CHECK.json`。该 CI 只证明无 ROS/Isaac 的纯逻辑层，
不等于物理仿真验收。

## 5. 未关闭事项

1. 历史 152 帧缺少测量时刻传感器原点，精确历史占据重建 `BLOCKED`。
2. 地面轴和完整自车几何包络等待机械模型人工复核。
3. Isaac 原始 TF 与 Ground Truth 的测量时刻语义等待运行审计。
4. 新安全状态机、预测门控、ICP 门限和队列统计未做本轮 Isaac 运行验收。
5. 活动仿真中的停车确认未执行，新的长距离运动被人工安全门禁阻塞。
6. 历史 3.07 倍实验的有效配置和源码提交不可证明。
7. 模块化仅完成低风险边界抽取，SLAM 节点仍保留较大的集成职责。

## 6. 结论

本轮达到：

- `STATIC_FIX_VERIFIED`
- `UNIT_TEST_PASS`
- 真实 ROS 参数快照 PASS
- ROS 双包构建 PASS
- 正式地图副本迁移 PASS

本轮不等同于：

- 全链路 `SIMULATION_TEST_PASS`
- 真实硬件验证
- 长距离运动安全批准
- 导师签字或学生答辩

总体状态：`V015_4_R1_CORE_REMEDIATION_PARTIAL_ACCEPTANCE`。
