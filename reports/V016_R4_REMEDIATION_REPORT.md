# Team TaiHe V016-R4 基础契约与可靠性整改报告

## 1. 结论

本轮从冻结提交 `30a79e4ceecbb36bd8a2b2d6d020ee883f32442a`
建立 `fix/v016-r4-foundation-contract`。测试基线代码提交为
`39289a2`。

状态：`PARTIAL_COMPLETION`

分类：`DEVELOPMENT_SELF_CHECK_ONLY_NOT_MENTOR_ACCEPTED`

本轮完成了停车证据、人工审批、地图事务、资产恢复、SLAM 时间状态、
ROS 资源定位、配置 Schema、依赖锁和 DDS 分级整改。坐标契约、
历史采集时刻、物理停车、实机标定、跨设备恢复及学生答辩仍未关闭。

## 2. 生产缺陷与修复

### R4-03 停车证据

生产路径：
`v015_3_manager.sh -> confirm_motion_stop.py -> ros_message_evidence.py
-> motion_stop_guard.evaluate_stop_evidence()`。

原函数先排序再检查时间顺序，导致倒序样本被修复为合法顺序；NaN 速度可进入
`max()` 后仍被判为停车；99 秒稀疏间隔可直接作为 99 秒“稳定停车”通过。

修复后按原始输入顺序拒绝倒序、重复、非有限值、缺失字段和超过 0.5 秒的
证据间隔。修复前 2 项失败，修复后专项 6 项及 ROS 消息回归 8 项通过。
物理停车仍为 `NOT_TESTED`。

### R4-04 人工审批

生产路径：
`scripts/create_github_release.sh -> RELEASE_READINESS_GATE.sh
-> check_human_review_gate.py`。

原门禁把空文件或只有表头的文件判为已批准，也没有审核人白名单、结论、
提交、时间和证据哈希校验。GitHub 发布脚本也未调用该门禁。

新门禁固定 8 个审核 ID，要求：

- `APPROVED` 总状态和逐项 `APPROVED` 结论；
- 被 `config/human_review_authority.json` 明确授权的人工身份；
- 完整 reviewed commit；
- 30 天内且不在未来的 UTC 时间；
- 项目内真实证据及精确 SHA-256；
- 无缺失、重复或额外审核项。

发布脚本现在先执行 readiness gate。当前无授权复核人，发布门禁保持
`BLOCKED_HUMAN_REVIEW_PENDING`。AI 未填写任何签名。

### R4-05 地图事务

生产函数：`slam_node.save_map()` 和 `verify_map_manifest()`。

旧保存流程先复制旧目录，再向副本写入新地图，导致旧代际文件残留并与新
manifest 混合。现在 staging 只包含本次完整重建；目标目录和 staging 继续
通过 `renameat2(RENAME_EXCHANGE)` 原子交换。空文件集、重复路径、非法哈希
和 `complete_file_set != true` 均被拒绝。

临时目录故障注入 16 项通过。正式地图 17 个文件哈希全部保持不变。

### R4-06 资产恢复

生产路径：
`fetch_remote_assets.sh -> check_asset_root.py
-> promote_asset_staging.py`。

新校验固定 10 个必需键，拒绝空清单、重复键、非法字段、宽松类型、
路径逃逸和与受信策略摘要不一致的清单。恢复先写入同文件系统 staging，
完成清单、大小和哈希验证后才原子提升；已有资产保留为 backup。

当前本机 `assets/external/robot/Sentry_fixed_2` 是解析到资产根外的历史
符号链接，新校验因此如实返回 `BLOCKED_ASSET_MANIFEST_INVALID`。本轮没有
覆盖或修复该本地资产布局，也没有重新下载远程资产。

### R4-02 SLAM 时间与状态

生产函数：`slam_node.on_cloud()`、`predict()`、`on_imu()`。

修复了两个混用点：

1. LiDAR 扫描时刻的 ICP 结果原先用最新里程计矩阵反算 `map_to_odom`；
   现在使用扫描时刻实际插值的 `prediction_odom_matrix`。
2. 首次 IMU 航向偏置原先使用最新里程计；现在必须能从 IMU 时间戳附近
   合法插值出里程计姿态。

21 项时间、几何和 ROS 节点测试通过。真实采集时刻同步仍为
`NOT_TESTED`，deskew 仍为 `NOT_APPLIED`。

### 其他 P1

- ROS launch 配置文件改由 `ament_index_python` 定位，已分别验证源码和安装布局。
- CI 使用 `requirements.lock` 安装并运行 `pip check`；本地校验增加 dpkg、
  CMake、GCC、colcon、ROS 发行版及 RMW。
- 配置 Schema 要求完整路径、运行模式、层级 owner/packages、模块策略和四项安全约束。
- 同节点 DDS 与两个独立进程的 DDS 已分别标识并测试；Isaac 通信未测。
- 参考工程许可证按模块和子模块整理，未确认许可证的项目明确保留未决状态。

## 3. 实际测试

最终本地测试：87 passed，0 failed，0 error，0 skipped。

ROS 2 构建：`sentry_slam`、`sentry_fusion` PASS。

运行时参数：55 个源码默认值、56 个 YAML 配置、57 个运行时参数，无不一致；
map 与 formal-map 目录均位于独立临时根。

同节点 DDS：PASS，明确为 `SAME_PROCESS_SELF_LOOPBACK`。

跨进程 DDS：PASS，两个独立 PID，payload 接收 1 次，`rmw_fastrtps_cpp`。

正式地图：17 个冻结文件 SHA-256 全部通过。

远程 CI：
`https://github.com/xkddyl/Team-TaiHe-Sentry/actions/runs/46287709196`
在提交 `cb52b2ba95a8ef38729314547c6b9c07a134e0dd` 上通过。
`pure-logic` 使用锁文件安装并用 `pip check` 验证；`ros-message-contract`
完成两个 ROS 包重建、节点/消息测试、故障注入及两份 DDS 回执。

前三轮 CI 失败均保留：首轮 ROS 容器缺 `python3-opencv`；第二轮默认
Python 3.14 与锁定的 SciPy ABI 不兼容；第三轮 `setup-python` 无 Ubuntu
26.04 的精确 `3.12.3` 补丁版本。最终使用 3.12 系列由 CI 实际选版并通过，
本机环境检查仍独立验证完整 `3.12.3`。

原始证据：
`runs/v016_r4/20261130T003726_CST/`。

## 4. 仍未验证

- `base_link -> SLAM planar frame` 固定旋转未获人工机械批准。
- 历史 152 关键帧缺少逐帧 rosbag、TF 和机械状态。
- 不能证明真实采集时刻同步或 Ground Truth 时间独立性。
- 未启动 Isaac，未执行机器人运动或物理停车。
- 实机标定、跨设备恢复和学生答辩未执行。
- 当前本地资产符号链接策略被新资产门禁阻断。
- 多个参考工程模块许可证仍未确认。
- 历史冻结指标保持原 FAIL：时间匹配约 88.45%、覆盖约 22.17%、
  ATE 约 0.256818 m、1440×1080 新帧率约 1.367 Hz。

## 5. 复现

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider
```

该命令只执行静态、合成和离线 ROS 测试，不启动运动。

## 6. 导师复核入口

- `runs/v016_r4/20261130T003726_CST/R4_TRACEABILITY_MATRIX.json`
- `runs/v016_r4/20261130T003726_CST/TEST_RESULT.json`
- `docs/audit/R4_COORDINATE_CONTRACT.md`
- `docs/audit/R4_TIME_SEMANTICS.md`
- `docs/audit/R4_REFERENCE_LICENSE_REVIEW.md`
- `reports/V016_R4_MENTOR_REVIEW.md`

本报告不构成导师验收、实车部署批准或独立审计结论。
