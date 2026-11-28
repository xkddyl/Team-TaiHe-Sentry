# V015.3 GitHub 远程存档与灾难恢复报告

生成时间：`2026-11-28T16:02:24.280908+00:00`

## 1. 结论

仓库：`https://github.com/xkddyl/Team-TaiHe-Sentry`

可见性：`private`

远程提交：`bf589cdb8744720419b00de038e21650801a8b47`

Release：`https://github.com/xkddyl/Team-TaiHe-Sentry/releases/tag/v015.3-handoff.2`
源码检查点：`v015.3-handoff.3`
发布类型：`Development Handoff / Pre-release / Partial Acceptance`

同机异路径远程恢复：`REMOTE_CLEAN_RECOVERY_PASS`。
跨设备恢复：`CROSS_DEVICE_RECOVERY_NOT_TESTED`。

V015.3 的技术状态仍为
`V015_3_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION`，不能描述为稳定版。

## 2. 最终门禁

| Gate | Result |
|---|---|
| G01 | PASS |
| G02 | PASS |
| G03 | PASS |
| G04 | PASS |
| G05 | PASS |
| G06 | PASS |
| G07 | PASS |
| G08 | PASS |
| G09 | PASS |
| G10 | PASS |
| G11 | PASS |
| G12 | PASS |
| G13 | PASS |
| G14 | PASS |
| G15 | PASS |
| G16 | PASS |
| G17 | PASS |
| G18 | PASS |
| G19 | PASS_WITH_LIMITS |
| G20 | PASS |

## 3. Release 附件

- `SENTRY_V015_3_ROBOT_RUNTIME_ASSETS.tar.zst`: 36782162 bytes; SHA-256 `f9c373158cd1eedce51c106946a37c3de643f91410c80f5aec9b847e0b0e6774`; https://github.com/xkddyl/Team-TaiHe-Sentry/releases/download/v015.3-handoff.2/SENTRY_V015_3_ROBOT_RUNTIME_ASSETS.tar.zst
- `SENTRY_V015_3_OPENCALIB_COMPAT.tar.zst`: 18460780 bytes; SHA-256 `5917f319dc35ffb42090e9bc7146a1c1c02e3a21c8728ae523aa50b33cb3c7ef`; https://github.com/xkddyl/Team-TaiHe-Sentry/releases/download/v015.3-handoff.2/SENTRY_V015_3_OPENCALIB_COMPAT.tar.zst
- `SENTRY_HISTORY_V013_V015_3.tar.zst`: 360936383 bytes; SHA-256 `4cf2976671c3dc68ad8b4223059fe59a70193980a1c3cafdb3d7c2b5c365eac8`; https://github.com/xkddyl/Team-TaiHe-Sentry/releases/download/v015.3-handoff.2/SENTRY_HISTORY_V013_V015_3.tar.zst
- `SENTRY_V015_3_PORTABLE.tar.zst`: 129062525 bytes; SHA-256 `948c7dfca1792305102a0f70cfca53acbfa2912741b73effe31cc0aebb7e6e6e`; https://github.com/xkddyl/Team-TaiHe-Sentry/releases/download/v015.3-handoff.2/SENTRY_V015_3_PORTABLE.tar.zst
- `SENTRY_V015_3_ACCEPTANCE.tar.zst`: 82414749 bytes; SHA-256 `5ddc0d57b3617ce4ff80a098ecce74be9809245852379049bff37ba4ffee2d63`; https://github.com/xkddyl/Team-TaiHe-Sentry/releases/download/v015.3-handoff.2/SENTRY_V015_3_ACCEPTANCE.tar.zst
- `SENTRY_V015_3_RUNTIME_LOGS_ARCHIVE.tar.zst`: 5178263 bytes; SHA-256 `1f1ec1b5000b1dc924162aafc3b93a7b985331da94e25b1d658a3d70f493cc7b`; https://github.com/xkddyl/Team-TaiHe-Sentry/releases/download/v015.3-handoff.2/SENTRY_V015_3_RUNTIME_LOGS_ARCHIVE.tar.zst

附件由 GitHub Release 实际托管。重新下载校验由隔离恢复流程执行。

## 4. 外部恢复源

- 已审查机器人私有资产：
  `https://github.com/xkddyl/sentry-simulation-assets`
- 官方 RMUL2027 场地：
  `https://github.com/hxyulin/rm-map-tools/releases/tag/rm2027-assets-20261015`
- OpenCalib 上游：
  `PJLab-ADG/SensorsCalibration@7fe8d46caac040cbcd89cc65e79e5519df01bcd4`
  (Apache-2.0)

机器人源 CAD/STL 使用私有资产仓库的 Git LFS；场地使用公开官方
模拟器 Release，不把场地副本再次上传。厂家手册及其它未授权材料不进入
远程仓库或 Release。

## 5. 路径解耦

`BOOTSTRAP.sh` 在克隆后的新绝对路径读取 Release 和外部资产，随后调用
`RELOCATE_PROJECT.sh` 更新场景、配置、启动脚本和文件索引。跨电脑不要求
`/home/xkddyl`、旧 V015 目录或旧用户名存在。

依赖图检查：21
个 USD 依赖文件，未解析项
0 个。

## 6. 隔离恢复过程

1. 从 GitHub clone 私有项目。
2. 从项目 Release 下载七个附件并校验 SHA-256。
3. clone 私有机器人资产仓库，执行 Git LFS pull 和 fsck。
4. 从公共官方 Release 下载 RMUL2027 simulator 并校验上游 SHA-256。
5. 在新资产根恢复 OpenCalib、机器人 USD 层级、场地和正式地图。
6. 执行路径重定位。
7. 从源码重新构建 `sentry_fusion` 和 `sentry_slam`。
8. Headless Mapping 实际进入 `RUNNING`。
9. Headless Fusion 实际进入 `FUSION_OK`，生成真实相机、LiDAR、投影、
   sparse depth、mask 和融合统计。
10. 发送安全停止并验证 `STOPPED`。

恢复记录：`/tmp/v0154_disaster_recovery_PryiuG`
（仅本次隔离测试，不依赖原工作区资产）。

## 7. 实际运行结果

- Mapping 状态：`RUNNING`
- Fusion 状态：`FUSION_OK`
- 相机可见点：`1061`
- 稀疏深度有效像素：`1061`
- 正式地图关键帧：`152`
- 位姿图边：`215`
- 机器人 USD 文本引用审计：
  `PASS`
  （旧路径命中
  `0`，
  未解析引用
  `0`）
- 最终状态：`STOPPED`

## 8. 安全与授权

秘密扫描：`PASS`，扫描
`505` 个文件及
`15` 个提交。

未上传：

- 完整混合权利 `SENTRY_ASSETS_BACKUP.tar.zst`；
- 场地资产的额外副本；
- Livox/海康厂家手册；
- 未经授权的私有机加工图纸和第三方文件；
- `.env`、GitHub 凭据、SSH 密钥、Codex 状态和私人聊天。

因此私人仓库存在不代表再分发授权。第三方资产的授权限制仍由
`RESTRICTED_ASSETS.md` 记录。

## 9. 工程记忆与下一任务

新的开发者/AI 可以仅通过仓库读取：

- `AGENTS.md`
- `project_memory/PROJECT_CONTEXT.md`
- `project_memory/DEVELOPMENT_HISTORY.md`
- `project_memory/DECISION_LOG.md`
- `project_memory/KNOWN_ISSUES.md`
- `project_memory/TASK_QUEUE.json`
- `project_memory/CHECKPOINT.json`
- `project_memory/NEXT_ACTION.md`
- `project_memory/RECOVERY_GUIDE.md`

优先任务：

- `P0-01` 底盘超时停车机制修复 — FAIL
- `P0-02` SLAM处理积压与实时性优化 — FAIL
- `P0-03` 概率占据地图覆盖率及正确性 — FAIL
- `P0-04` 轨迹评价及位姿图优化验证 — PASS_WITH_LIMITS
- `P1-05` 相机writer与真实图像吞吐优化 — FAIL
- `P1-06` 独立遮挡样本复测 — PASS
- `P1-07` 动态雷视投影独立评价 — BLOCKED
- `P0-08` 正式地图保护及综合回归 — PASS

## 10. 恢复命令

```bash
git clone https://github.com/xkddyl/Team-TaiHe-Sentry.git
cd Team-TaiHe-Sentry
export ISAAC_SIM_ROOT=/path/to/isaac-sim
./BOOTSTRAP.sh --download-assets
./CHECK_ENVIRONMENT.sh
./CHECK_PROJECT_STATE.sh
./RESUME_DEVELOPMENT.sh
```

若没有兼容 NVIDIA GPU 或 Isaac Sim，只能进行源码、地图和报告分析，不能
声称通过 RTX/PhysX 验收。

## 11. 已知限制

- 只在当前主机的新绝对路径执行过远程恢复；
- 没有第二台电脑，因此跨设备恢复为 `NOT_TESTED`；
- 当前技术 FAIL/BLOCKED 不因远程存档成功而消失；
- GitHub 远程持久性依赖账号、仓库和 Release 权限；
- 本地同盘备份仍不能抵御整盘损坏。
