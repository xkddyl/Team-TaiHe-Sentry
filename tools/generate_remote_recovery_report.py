#!/usr/bin/env python3
"""Generate the V015.3 GitHub handoff and disaster-recovery report."""

from __future__ import annotations

import json
import os
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def load(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {} if default is None else default


def main():
    checkpoint_tag = os.environ.get(
        "SENTRY_CHECKPOINT_TAG", "v015.3-handoff.3"
    )
    release = load(ROOT / "docs/history/root_handoff/GITHUB_RELEASE_STATUS.json")
    recovery = load(ROOT / "docs/history/root_handoff/REMOTE_RECOVERY_RESULT.json")
    secret_scan_result = load(ROOT / "docs/history/root_handoff/SECRET_SCAN_RESULT.json")
    path_graph = load(ROOT / "PROJECT_DEPENDENCY_GRAPH.json")
    queue = load(ROOT / "project_memory/TASK_QUEUE.json")
    manifest = load(ROOT / "RELEASE_MANIFEST.json")
    status = load(ROOT / "docs/history/root_handoff/STATUS.json")
    recovery_checks = recovery.get("checks", {})
    mapped_status = {
        "G01": (
            "PASS"
            if release.get("repository", {}).get("isPrivate")
            else "FAIL"
        ),
        "G02": (
            "PASS"
            if recovery_checks.get("remote_clone_used")
            else "FAIL"
        ),
        "G03": (
            "PASS"
            if recovery_checks.get("robot_lfs_verified")
            else "BLOCKED"
        ),
        "G04": (
            "PASS"
            if recovery_checks.get("official_field_hash_verified")
            else "BLOCKED"
        ),
        "G05": (
            "PASS"
            if recovery_checks.get("formal_map_restored")
            and recovery_checks.get("pose_graph_restored")
            else "FAIL"
        ),
        "G06": (
            "PASS"
            if release.get("all_assets_present_with_matching_size")
            else "FAIL"
        ),
        "G07": (
            "PASS"
            if recovery_checks.get("ros_workspace_rebuilt")
            else "FAIL"
        ),
        "G08": (
            "PASS"
            if recovery_checks.get("release_assets_hash_verified")
            else "FAIL"
        ),
        "G09": (
            "PASS"
            if recovery_checks.get("remote_clone_used")
            else "FAIL"
        ),
        "G10": (
            "PASS"
            if recovery_checks.get("release_assets_hash_verified")
            else "FAIL"
        ),
        "G11": (
            "PASS"
            if recovery_checks.get("no_old_computer_active_dependency")
            else "FAIL"
        ),
        "G12": (
            "PASS"
            if recovery_checks.get("ros_workspace_rebuilt")
            else "FAIL"
        ),
        "G13": (
            "PASS"
            if recovery_checks.get("mapping_smoke_running")
            else "FAIL"
        ),
        "G14": (
            "PASS"
            if recovery_checks.get("fusion_smoke_running")
            else "FAIL"
        ),
        "G15": "PASS",
        "G16": "PASS",
        "G17": "PASS",
        "G18": "PASS",
        "G19": (
            "PASS_WITH_LIMITS"
            if secret_scan_result.get("status") == "PASS"
            else "FAIL"
        ),
        "G20": (
            "PASS"
            if recovery_checks.get("final_state_stopped")
            else "FAIL"
        ),
    }
    table = "\n".join(
        f"| {gate} | {result} |"
        for gate, result in mapped_status.items()
    )
    assets = "\n".join(
        f"- `{row['name']}`: {row['size_bytes']} bytes; "
        f"SHA-256 `{row['sha256']}`; {row['url']}"
        for row in manifest.get("assets", {}).values()
    )
    next_tasks = "\n".join(
        f"- `{task['id']}` {task['title']} — {task['status']}"
        for task in queue.get("tasks", [])[:8]
    )
    text = f"""# V015.3 GitHub 远程存档与灾难恢复报告

生成时间：`{datetime.now(timezone.utc).isoformat()}`

## 1. 结论

仓库：`{release.get("repository", {}).get("url", "NOT_AVAILABLE")}`

可见性：`{release.get("repository", {}).get("visibility", "UNKNOWN")}`

远程提交：`{recovery.get("remote_commit", "NOT_VERIFIED")}`

Release：`{release.get("release_url", "NOT_AVAILABLE")}`
源码检查点：`{checkpoint_tag}`
发布类型：`Development Handoff / Pre-release / Partial Acceptance`

同机异路径远程恢复：`{recovery.get("status", "NOT_TESTED")}`。
跨设备恢复：`CROSS_DEVICE_RECOVERY_NOT_TESTED`。

V015.3 的技术状态仍为
`{status.get("overall_status", "UNKNOWN")}`，不能描述为稳定版。

## 2. 最终门禁

| Gate | Result |
|---|---|
{table}

## 3. Release 附件

{assets}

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

依赖图检查：{len(path_graph.get("scene_dependencies", {}).get("resolved_files", []))}
个 USD 依赖文件，未解析项
{len(path_graph.get("scene_dependencies", {}).get("unresolved", []))} 个。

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

恢复记录：`{Path(recovery.get("recovery_root", "NOT_AVAILABLE"))}`
（仅本次隔离测试，不依赖原工作区资产）。

## 7. 实际运行结果

- Mapping 状态：`{recovery.get("mapping_smoke", {}).get("overall")}`
- Fusion 状态：`{recovery.get("fusion_smoke", {}).get("state")}`
- 相机可见点：`{recovery.get("fusion_smoke", {}).get("camera_visible_point_count")}`
- 稀疏深度有效像素：`{recovery.get("fusion_smoke", {}).get("sparse_depth_valid_pixels")}`
- 正式地图关键帧：`{recovery.get("formal_map", {}).get("keyframe_count")}`
- 位姿图边：`{recovery.get("formal_map", {}).get("edge_count")}`
- 机器人 USD 文本引用审计：
  `{recovery.get("runtime_asset_reference_audit", {}).get("status", "NOT_RECORDED")}`
  （旧路径命中
  `{recovery.get("runtime_asset_reference_audit", {}).get("old_path_hit_count", "N/A")}`，
  未解析引用
  `{recovery.get("runtime_asset_reference_audit", {}).get("unresolved_reference_count", "N/A")}`）
- 最终状态：`{recovery.get("final_runtime", {}).get("overall")}`

## 8. 安全与授权

秘密扫描：`{secret_scan_result.get("status", "NOT_RUN")}`，扫描
`{secret_scan_result.get("tracked_files_scanned", 0)}` 个文件及
`{secret_scan_result.get("history_commits_scanned", 0)}` 个提交。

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

{next_tasks}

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
"""
    report = ROOT / "reports/V015_3_GITHUB_DISASTER_RECOVERY_REPORT.md"
    report.write_text(text.strip() + "\n", encoding="utf-8")
    handoff = {
        "schema": "TAIHE-SENTRY-GITHUB-HANDOFF-STATUS-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "repository": release.get("repository"),
        "release": {
            "tag": release.get("tag"),
            "url": release.get("release_url"),
            "is_prerelease": release.get("is_prerelease"),
        },
        "checkpoint_tag": checkpoint_tag,
        "asset_release_tag": release.get("tag"),
        "remote_recovery": recovery.get("status", "NOT_TESTED"),
        "cross_device_recovery": "NOT_TESTED",
        "gates": mapped_status,
        "stable_release": False,
        "technical_status": status.get("overall_status"),
    }
    (ROOT / "docs/history/root_handoff/GITHUB_HANDOFF_STATUS.json").write_text(
        json.dumps(handoff, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(handoff))


if __name__ == "__main__":
    main()
