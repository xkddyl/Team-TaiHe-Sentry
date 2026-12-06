# Team-TaiHe-Sentry V016

当前阶段：工程收尾完成后的成果展示与独立技术评审准备，**READY_FOR_REVIEW_WITH_LIMITS**。PB自定义控制器仍为NOT_TESTED，PB整体待验收；不启动BIT，不解除运行和发布门禁。

## 当前入口

- 当前版本：`git rev-parse HEAD`；分支 `fix/v016-night-reliability-20261206`。
- 整改矩阵：[N01—N53与C01—C13](manifests/V016_INDEPENDENT_REMEDIATION.json)。原审计证据与本轮证据独立保存。
- 当前任务：[NEXT_ACTION](project_memory/NEXT_ACTION.md)，[TASK_QUEUE](project_memory/TASK_QUEUE.json)。
- 成果页面：`bash scripts/SHOW_CURRENT_RESULTS.sh`，生成 `runs/current_results/index.html`。不启动Isaac或运动控制。
- 环境检查：`bash CHECK_ENVIRONMENT.sh`、`bash CHECK_PROJECT_STATE.sh`。
- 恢复：[RECOVERY_GUIDE](project_memory/RECOVERY_GUIDE.md)。外部CAD、场地、Isaac及ROS环境不包含在源码bundle中。
- 离线测试：`source /opt/ros/jazzy/setup.bash` 后执行 `PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider`；以本轮回执为准。
- 历史成果：[PB历史索引](manifests/PB_HISTORY_INDEX.json)，[整理前README及状态](docs/history/pre_independent_audit_resume/README.md)。
- 许可证：[第三方声明](THIRD_PARTY_NOTICES.md)。旧版本独立分发仍需履行许可证义务。

## 目录职责与保留限制

`ros2_ws/` 正式包；`tools/` Python工具；`scripts/` shell入口；`config/`配置；`runs/`原始证据；`reports/`报告；`manifests/`版本及资产清单；`project_memory/`当前状态；`docs/history/`原状态快照。

已实际迁移74个根目录文件，根目录跟踪文件从146减至72。旧V014/V015.2入口在 `scripts/legacy/`，历史文档和状态在 `docs/history/root_handoff/`，逐文件映射见 `manifests/FINAL_PATH_MIGRATION.json`。原历史回执中的旧路径以其原始Git版本为准；现行入口引用已适配。旧overlay、未知目录、冻结地图和失败记录保留。历史状态文件不构成当前验收证明。

通用四舵轮底盘历史实验限定通过；连续轨迹物理误差恶化记录保留。真实雷达、相机、标定与感知由另一位队友负责。当前不进行运动实验。

## 展示及受控恢复

- 历史回放位于成果页面中，仅浏览器绘制原PhysX记录，不是新仿真实验。
- 静态预览：`python3 -m tools.preview_static_model chassis` 或 `sentry`，默认只显示文件路径；明确加 `--open` 才尝试切换已保存且停止的现有GUI。无实例时拒绝，不启动新实例。
- 新检查点受控恢复：`python3 tools/restore_checkpoint.py 包.tar.gz 新目录`，先验证清单、哈希和bundle版本，再提升；绝不合并已有目录。外部资产及环境单独恢复。
- 最终回执：`runs/final_closeout_20261206/`。完整旧工程/实车运行限制仍见整改矩阵。
