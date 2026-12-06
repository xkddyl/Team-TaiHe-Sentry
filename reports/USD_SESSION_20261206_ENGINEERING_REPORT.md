# USD 依赖恢复与 Isaac 原场景验证报告（2026-12-06）

本轮两个核心阻塞已解除：完整融合场景已形成可迁移依赖包并在 GUI 加载；先连接用户原实例，再经明确授权正常重启解决 ROS 库路径问题。原场景七类消息已由独立 ROS 进程收到。范围为静止场景的数据格式与接口验证，整体工程仍是开发自检阶段，未经人工验收。

## 一、实际基线与保存位置

仓库：`https://github.com/xkddyl/Team-TaiHe-Sentry.git`；工作树：`/home/xkddyl/RoboMaster/Taihe-sentry/sentry`；分支：`fix/v016-night-reliability-20261206`。
起始提交 `d4cb49c254d6985adbc548596687826fa5743d5c`，最终生产代码和实测提交 `b532a6f4c8e61947fac8bf7cfeb8b3325ea75b56`。最终交付提交及 bundle 哈希见仓库外 `../DELIVERY_USD_SESSION_20261206.json`（交付提交后生成，避免自引用 SHA）。没有合并 main、修改冻结标签或推送远端。
上一轮报告、165 项测试和构建产物完整保留。本轮 ROS 包源码未改；不是重新构建两包，而是复用上一轮隔离安装，并核对模块确实从 `runs/night_20261206/final-install` 导入。

## 二、四处绝对引用与嵌套依赖

| 所属 layer | 类型 | 原绝对目标文件 | 结果 |
| --- | --- | --- | --- |
| Sentry_V015_RMUL2027_3V3.usda | sublayer | Sentry_V014_2_RMUL2027_3V3.usda | 派生副本按 layer 相对寻址 |
| Sentry_S_ROS_FUSION_01_SENSORS_v014.usda | sublayer | Sentry_S_ROS_FUSION_01_SENSORS_v005.usda | 派生副本按 layer 相对寻址 |
| Sentry_S_ROS_FUSION_01_SENSORS_v005.usda | sublayer | Sentry_Fixed_NoContact_v2.usda | 派生副本按 layer 相对寻址 |
| Sentry_S_ROS_FUSION_01_SENSORS_v005.usda | prim reference | Sentry_Engineering_Swerve_GUI_v004.usda | 派生副本按 layer 相对寻址 |

完整绝对路径、实际 layer、SHA、入口到该层的链及继续向下的依赖边保存在 `runs/usd_session_20261206/assets/FOUR_REFERENCE_MAPPING.json`。目标文件本机实际存在；之前失败的是恢复目录的闭包/路径可移植性，而非这四个源文件物理丢失。继续追踪到 InertiaConvention、MechanicalPreparation、RobotBaseline_v004.usdc、RootIsolation 和 RMUL 场地 model.usdc，共 13 层；没有删除或隐藏部件。

新增 `scripts/derive_portable_usd.py` 使用现有 Isaac Python 的 UsdUtils、Sdf、Ar，解析文本、二进制及未选 variant 的资产字段；逐层重新锚定引用，拷贝到新包后检查依赖不逃逸、组合错误、拓扑、原始/派生哈希。缺文件、超授权根、已有目标、dirty 源层和包内报告路径均拒绝。仅本地授权资产根可用；不支持多个进程向同一目标并发生成。

旧源/资产没有被就地改写。初始派生包整包改名后，独立新 Python 进程从 `/tmp` 解析成功，排除了工作目录和已打开源层缓存的依赖。最终时间修复包为 **13 层、248 prim、0 unresolved、0 composition error**；原包247 prim，增加的1个节点是仿真时间读取节点。

资产清单结果与 GUI 加载结果分别在 `assets/fusion_tf_fixed_derivation.json` 和 `isaac/open_tf_fixed.json`。初始包还在原 PID30940 内以次级 Stage 只读加载，确认未改原 World0；最终包在替代 GUI 中实际加载、渲染并发布传感器消息。离线 USD 为0.26.8，GUI内 USD为0.25.11，均实测。

## 三、生产修复及真实失败回归

1. **恢复资产仍依赖旧主机绝对路径**：完整闭包派生工具替代简单按cwd拼接；二进制、同名文件、迁移、未选variant、缺文件和越权负例通过。原始资源/来源哈希可追溯。
2. **派生报告可覆盖刚验证的USD**：独立审查复现后，禁止report落在输出包内，外部报告排他创建。**内存dirty层与磁盘哈希不一致**：拒绝dirty源层，不Reload、不Save。证据 `assets/REVIEW_HARDENING_RESULT.json`。
3. **原验收工具会创建控制发布者，不适合本轮**：在原 `tools/run_v014_3v3_sensor_acceptance.py` 增加明确的 `--observe-only` 分支，只订阅，不启动旧main控制逻辑；保存消息CDR、JSONL、类型、frame、时间戳、QoS、GID及频率。
4. **停止后发布者消失导致错误判定**：真实首轮收到消息，但final graph无publisher，错误返回NOT_TESTED。最小负例复现后，每秒保留图快照并按GID累计期间端点，保留initial/final图，不把空图当PASS。证据 `sensors/GRAPH_HISTORY_RESULT.json`。
5. **原融合场景动态TF时间恒为0**：第二轮677条raw TF时间全0，读取场景证明timeStamp输入无连接。修改已有 `scenes/Sentry_V015_3_RMUL2027_3V3.usda` overlay，同图新增ReadSimulationTime并接入timeStamp；未在接收端改写旧消息。同时声明0–3600 timeCode、60tcps，消除无时间范围导致GUI默认约0.042秒循环。独立mapping overlay不在本次修复范围。
6. **静态TF晚加入收不到缓存**：观察器原BEST_EFFORT不符合已安装tf2静态订阅的RELIABLE+TRANSIENT_LOCAL配置。只修正静态TF订阅QoS，未伪造或重发消息。第三轮在播放约5秒后加入，真实收到了4条缓存静态变换。

各负例失败输出均保留，没有以新成功结果覆盖旧失败。修改对应本地提交见 `git log d4cb49c..b532a6f4c8e61947fac8bf7cfeb8b3325ea75b56`。

## 四、Isaac连接与现场保护

真实技能：`/home/xkddyl/RoboMaster/isaacsim-skill-source/skills/isaac-sim-remote/SKILL.md`，支持现有localhost Python server。此前子代理PID/socket隔离限制仍可复现，但本轮主代理已获本机执行环境，成功核对原PID30940、启动命令及8226监听归属并连接；没有修改访问控制来绕过隔离。

原实例Isaac6.0.1，匿名dirty World0、timeline停止、Bridge禁用。先只读，用户随后明确允许丢弃World0并切换。启用Bridge暴露 `libament_index_cpp.so` 加载失败；官方检查器在source Jazzy和配置现有库目录后通过，证明无需重装。已安装扩展源码要求Linux库路径在进程启动前配置。

用户进一步明确允许正常重启。原实例通过应用退出API关闭；先关本轮派生stage以消除退出提示，确认PID及端口消失后才执行原 `tools/launch_gui.sh`。替代PID **61938**，ROS domain **57**，FastDDS；core/bridge/nodes已启用；接口仅`127.0.0.1:8226`，**require_auth=true**，用原 `tools/gui_link.py` 读取受保护日志中的令牌，没有在证据中记录令牌。原实例与替代实例严格区分，无并行第二实例。

最终stage：`/home/xkddyl/RoboMaster/Taihe-sentry/sentry/runs/usd_session_20261206/assets/fusion_portable_tf_fixed/assets/1b3a7f2516f131ff890a04b5d2230fe50ce67f0909d12020df2df4b02d9d3e75/Sentry_V015_3_RMUL2027_3V3.usda`。最终timeline **stopped=true / playing=false / time=0**，GUI保留供用户检查；没有关闭其他进程。静止观察检查11个零速度目标、无控制订阅/脚本节点；零目标和仿真位姿观察不构成实车停车证明。

## 五、独立消息与测试结果

最后一次独立进程观察20秒，播放延迟加入，回执 `sensors/project_observation_03/RESULT.json`、`messages.jsonl`及每类首条原始CDR，命令回执退出0。表中Hz是接收消息首末间隔统计，非真实硬件采样率；静态TF是缓存突发投递，不能解释为高频传感器。

| 类别 | 实际话题 | 消息数 | 接收间隔Hz | 格式错误数 |
| --- | --- | ---: | --- | ---: |
| image | `/sentry/camera/image_raw` | 35 | 1.804 | 0 |
| camera_info | `/sentry/camera/camera_info` | 121 | 6.083 | 0 |
| lidar | `/sentry/lidar/points` | 121 | 6.083 | 0 |
| imu | `/sentry/imu` | 727 | 36.455 | 0 |
| clock | `/clock` | 727 | 36.610 | 0 |
| tf | `/tf_isaac_raw` | 727 | 36.608 | 0 |
| tf_static | `/tf_static` | 4 | 缓存一次性投递，不计采样频率 | 0 |

全部动态流无重复或倒序源时间戳；动态TF从约2.671秒推进到14.771秒，与clock同源。静态TF时间0保留，其3次重复是四条固定变换的合法零时间，不制造非零时间。发布者均RELIABLE；静态TF四个publisher为TRANSIENT_LOCAL，其余VOLATILE。各端点名称、GID、frame_id和完整QoS见回执，DDS未提供的history/depth以UNKNOWN/0原样保留。DDS GID并非OS PID；本轮用stage图、单实例身份、domain和启停期间消息交叉关联来源，不宣称DDS单独证明PID。

观察的是 `/tf_isaac_raw`，不是未经启动的标准化 `/tf` 链。没有启动融合、SLAM或自主执行链来制造通过。

最终代码 `b532a6f4c8e61947fac8bf7cfeb8b3325ea75b56`：系统ROS环境 **172 passed / 0 failed / 9 skipped**，这9项在现有Isaac Python单独 **9 passed / 0 failed**，共181项不同用例。日志 `final_all_tests.*`、`final_usd_tests.*`。早期pytest顶层importorskip导致整体0项收集/退出5，已改为逐模块skipif并保留失败回执；Isaac Python缺pytest，复用已安装系统dist-packages，无安装新环境。

本轮新构建包数0，复用且验证安装来源的包数2；包源码与起始提交无差异。17个冻结地图哈希均未变，见 `final_maps.*`。最终12层外部依赖保持原哈希；仅本仓库融合overlay按本轮提交有意改变。最终派生包在GUI使用后逐文件哈希仍匹配，见 `assets/final_hash_preservation.*`。

## 六、限制与未完成问题

- 最后一轮相机接收间隔约1.804Hz，仍不足历史5Hz门槛；本轮条件与历史不同，不覆盖历史FAIL。画面已有真实像素，但视野主要为近处大面积平面，未验收覆盖或标定。
- PhysX持续报getMaterialFromInternalFaceIndex警告；源闭包完整不等于物理材料/碰撞质量通过。保留脱敏原始日志，后续独立定位，未移除部件或放宽检查。
- 历史时间匹配88.45%、地图覆盖22.17%、ATE0.256818m及历史相机失败继续保留；没有复造轨迹复算。
- 固定Release缓存及缺失资产commit的跨机下载恢复，与本机可迁移闭包是不同验收；该历史恢复问题未借本轮通过消失。
- 机械轴向、实装外参/测量时刻、真实MID360扫描及逐点去畸变、物理停车、实机安全审批、学生答辩仍需人工审核。

## 七、恢复入口

先 `cd /home/xkddyl/RoboMaster/Taihe-sentry/sentry`，阅读 `project_memory/NEXT_ACTION.md`。源码bundle与本地证据/派生资产归档由 `../DELIVERY_USD_SESSION_20261206.json` 指向；不上传私人资产。恢复代码可使用 `git clone <bundle> <新目录>`；证据归档只解包至对应新工作树，再核对SHA256SUMS。原历史安装overlay不包含在本轮证据归档，若迁机则按原工程两包构建流程重建。

复现只读订阅（需要目标实例正在进行已批准的静止播放；当前交付时已停止）：

```bash
source /opt/ros/jazzy/setup.bash
source runs/night_20261206/final-install/setup.bash
python3 tools/run_v014_3v3_sensor_acceptance.py --observe-only --domain 57 --duration 20 --tf-topic /tf_isaac_raw --output runs/new_static_observation
```

新输出目录必须不存在。GUI身份用 `python3 tools/gui_link.py status` 查询，不打印令牌。远端执行本轮payload时有PID与stage断言，防止对换过的实例误操作；重启后必须重新核对身份，不能盲用旧PID。

重新派生的完整参数在 `assets/REPRODUCE.sh`；该脚本不会启动Kit。所有最终状态只绑定本报告场景与时间窗，不表示稳定版或全工程完成。

## 八、实际改善

起始时恢复目录缺乏可移植闭包、无法观察宿主实例、没有原场景传感器回执；现在有哈希可追溯的13层包、实际GUI加载与认证连接、七类原场景消息原始证据，并修复了真实动态TF时间缺失与观察器生命周期/QoS缺陷。工程仍保留性能、物理及人工审核边界。
