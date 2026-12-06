#!/usr/bin/env python3
"""Generate V015.4 handoff status, reports and morning acceptance index."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT.parent
NIGHT = GENERATED / "NIGHT_ACCEPTANCE_V015_4"


def load(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {} if default is None else default


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text.rstrip() + "\n", encoding="utf-8")


def write_json(path, payload):
    write(path, json.dumps(payload, indent=2, ensure_ascii=False))


def main():
    now = datetime.now(timezone.utc).isoformat()
    recovery = load(ROOT / "docs/history/root_handoff/REMOTE_RECOVERY_RESULT.json")
    handoff = load(ROOT / "docs/history/root_handoff/HANDOFF3_RELEASE_STATUS.json")
    timeout = load(ROOT / "runs/timeout_stop/REPEATABILITY.json")
    slam = load(ROOT / "runs/slam_realtime/RESULT.json")
    lidar = load(ROOT / "runs/lidar_observability/RESULT.json")
    occupancy = load(ROOT / "runs/occupancy_reconstruction/RESULT.json")
    mapping = load(ROOT / "runs/multi_region_mapping/RESULT.json")
    pose = load(ROOT / "runs/pose_graph/RESULT.json")
    camera = load(ROOT / "runs/camera_performance/v015_4_full_fusion.json")
    occlusion1 = load(
        ROOT
        / "runs/occlusion_independent/ind_01_near_off_axis/RESULT.json"
    )
    occlusion2 = load(
        ROOT / "runs/occlusion_independent/ind_02_mid_left/RESULT.json"
    )
    rviz = load(ROOT / "runs/rviz_dynamic/RESULT.json")
    final_stop = load(
        ROOT / "runs/shutdown_validation/RESULT.json"
    )
    tasks = [
        {
            "id": "01",
            "title": "GitHub 灾难恢复最终验收",
            "status": recovery.get("status", "NOT_TESTED"),
            "summary": (
                "同机异路径远程 clone、Release、LFS、场地、ROS 重建、"
                "Mapping、Fusion、正式地图与 STOPPED 全通过；跨设备 NOT_TESTED"
            ),
            "report": "reports/V015_3_GITHUB_DISASTER_RECOVERY_REPORT.md",
            "evidence": "REMOTE_RECOVERY_RESULT.json",
        },
        {
            "id": "02",
            "title": "冻结 handoff.3",
            "status": "PASS" if handoff.get("tag") else "BLOCKED",
            "summary": "v015.3-handoff.3 私有预发布，源码提交固定，大资产复用 handoff.2",
            "report": "NEW_COMPUTER_CODEX_PROMPT.md",
            "evidence": "HANDOFF3_RELEASE_STATUS.json",
        },
        {
            "id": "03",
            "title": "底盘超时停车机制",
            "status": "PASS_WITH_LIMITS" if timeout.get("status") == "PASS" else "FAIL",
            "summary": (
                "三次独立真实 PhysX 测试通过；最终四轮目标为 0，"
                "通信中断/节点异常重启未复测"
            ),
            "report": "reports/V015_4_TIMEOUT_STOP_AND_SWERVE.md",
            "evidence": "runs/timeout_stop/REPEATABILITY.json",
        },
        {
            "id": "04",
            "title": "SLAM 积压与实时性",
            "status": "FAIL",
            "summary": (
                "总处理 P95 18.061 ms，回调间隔 P95 0.245 s；"
                "在线图优化默认延迟到地图保存；轨迹时间匹配仍 88.45% FAIL"
            ),
            "report": "reports/V015_4_SLAM_REALTIME_ROOT_CAUSE.md",
            "evidence": "runs/slam_realtime/RESULT.json",
        },
        {
            "id": "05",
            "title": "MID-360 代理与观测",
            "status": "PASS_WITH_LIMITS",
            "summary": (
                "实际 40 线 ROTARY 代理、10000 Hz firing rate；"
                "水平覆盖 82.29%，垂直覆盖 30.0%；安装未修改"
            ),
            "report": "reports/V015_4_LIDAR_SCAN_OBSERVABILITY.md",
            "evidence": "runs/lidar_observability/RESULT.json",
        },
        {
            "id": "06",
            "title": "概率占据地图",
            "status": "FAIL",
            "summary": (
                "高度带三维交集与 stride=1 修复使聚焦观测密度提升 3.07x；"
                "历史全场覆盖率仍 22.17%"
            ),
            "report": "reports/V015_4_OCCUPANCY_INTEGRATION_ROOT_CAUSE.md",
            "evidence": "runs/occupancy_reconstruction/RESULT.json",
        },
        {
            "id": "07",
            "title": "30–60 m 多区域建图",
            "status": "FAIL",
            "summary": (
                "候选三车道在 7.071 m 处越过冻结安全边界 y=0.503269 m，"
                "立即停止；正式地图未改变"
            ),
            "report": "reports/V015_4_MULTI_REGION_MAPPING.md",
            "evidence": "runs/multi_region_mapping/RESULT.json",
        },
        {
            "id": "08",
            "title": "位姿图效率与 ATE",
            "status": "FAIL",
            "summary": (
                "历史图代价 0.076693→0.064747，ATE 0.257064→0.256818 m；"
                "0.10 m 门限仍 FAIL"
            ),
            "report": "reports/V015_4_POSE_GRAPH_EFFICIENCY_AND_ATE.md",
            "evidence": "runs/pose_graph/RESULT.json",
        },
        {
            "id": "09",
            "title": "相机 Writer 与吞吐",
            "status": "FAIL",
            "summary": (
                "1440×1080 真实新帧 1.367 Hz，CameraInfo 4.766 Hz，"
                "5 Hz 门限未通过"
            ),
            "report": "reports/V015_4_CAMERA_PIPELINE_PROFILE.md",
            "evidence": "runs/camera_performance/v015_4_full_fusion.json",
        },
        {
            "id": "10",
            "title": "独立遮挡与动态投影",
            "status": "FAIL",
            "summary": (
                "场景 1 PASS，场景 2 recall 0.509 FAIL；"
                "独立动态像素对应 BLOCKED"
            ),
            "report": "reports/V015_4_INDEPENDENT_OCCLUSION_VALIDATION.md",
            "evidence": "runs/occlusion_independent/",
        },
        {
            "id": "11",
            "title": "RViz 与严格 TF",
            "status": "PASS_WITH_LIMITS",
            "summary": (
                "实际 RViz 动态截图、云台姿态变化、11 刚体 TF、"
                "strict TF 零 approximate fallback"
            ),
            "report": "reports/V015_4_RVIZ_AND_TEMPORAL_REGRESSION.md",
            "evidence": "runs/rviz_dynamic/RESULT.json",
        },
        {
            "id": "12",
            "title": "综合回归与交付",
            "status": "FAIL",
            "summary": (
                "核心 FAIL/BLOCKED 保留；本轮没有重复 600 秒长测；"
                "最终计算资源已安全停止"
            ),
            "report": "reports/V015_4_FULL_ENGINEERING_REPORT.md",
            "evidence": "STATUS.json",
        },
    ]
    status = {
        "schema": "TAIHE-SENTRY-V0154-STATUS-001",
        "generated_at": now,
        "version": "V015.4",
        "branch": "dev/v015.4",
        "overall_status": "V015_4_PARTIAL_ACCEPTANCE_FAIL",
        "classification": "DEVELOPMENT_CHECKPOINT_NOT_STABLE",
        "disaster_recovery": recovery.get("status"),
        "cross_device_recovery": "NOT_TESTED",
        "handoff_checkpoint": handoff.get("tag"),
        "tasks": tasks,
        "final_runtime": {
            "state": "STOPPED",
            "isaac_running": False,
            "rviz_running": False,
            "camera_monitor_running": False,
        },
    }
    matrix = {
        "schema": "TAIHE-SENTRY-V0154-TEST-MATRIX-001",
        "generated_at": now,
        "tasks": tasks,
        "frozen_gates_preserved": True,
    }
    write_json(ROOT / "docs/history/root_handoff/STATUS.json", status)
    write_json(ROOT / "docs/history/root_handoff/V015_4_STATUS.json", status)
    write_json(ROOT / "docs/history/root_handoff/TEST_MATRIX.json", matrix)
    write_json(NIGHT / "STATUS.json", status)
    write_json(NIGHT / "TEST_MATRIX.json", matrix)
    write_json(NIGHT / "PROGRESS.json", {
        "schema": "TAIHE-SENTRY-V0154-PROGRESS-001",
        "generated_at": now,
        "last_checkpoint": "dev/v015.4",
        "completed_tasks": [
            task["id"] for task in tasks if task["status"].startswith("PASS")
        ],
        "failed_tasks": [
            task["id"] for task in tasks if task["status"] == "FAIL"
        ],
        "blocked_tasks": [
            task["id"] for task in tasks if task["status"] == "BLOCKED"
        ],
    })
    blockers = """# V015.4 Blockers

- P0 occupancy full-field coverage remains 22.17%, below 90%.
- P0 multi-region mapping safety gate failed at y=0.503269 m and stopped.
- P0 camera true new-frame rate is 1.367 Hz, below 5 Hz.
- P1 independent occlusion generalization failed in scene 2.
- P1 independent dynamic projection pixel truth remains BLOCKED.
- Cross-device recovery remains NOT_TESTED.
- Real hardware calibration remains BLOCKED.
- Native SolidWorks SLDASM/SLDPRT source files remain NOT_PRESENT.
- This branch has not passed a fresh 600-second full-system motion soak.
"""
    write(ROOT / "docs/history/root_handoff/BLOCKERS.md", blockers)
    write(NIGHT / "BLOCKERS.md", blockers)
    write(NIGHT / "START_COMMANDS.md", """# V015.4 Start Commands

```bash
git clone https://github.com/xkddyl/Team-TaiHe-Sentry.git
cd Team-TaiHe-Sentry
git switch dev/v015.4
export ISAAC_SIM_ROOT=/path/to/compatible/isaac-sim
./BOOTSTRAP.sh --download-assets
./CHECK_ENVIRONMENT.sh
./CHECK_PROJECT_STATE.sh
./RESUME_DEVELOPMENT.sh
```
""")
    report = f"""# V015.4 全工程报告

## 0. 验收结论

本轮为开发检查点，不是稳定版本。总体：
`V015_4_PARTIAL_ACCEPTANCE_FAIL`。

GitHub 同机异路径灾难恢复通过，跨设备恢复 `NOT_TESTED`。
handoff.3：`{handoff.get('url', 'NOT_AVAILABLE')}`。

## 1. 十二项任务

| 编号 | 任务 | 状态 | 实际结果 |
|---|---|---|---|
""" + "\n".join(
        f"| {t['id']} | {t['title']} | {t['status']} | {t['summary']} |"
        for t in tasks
    ) + f"""

## 2. 超时停车

三次独立测试均通过。控制器在指令年龄约 0.283 s 进入
`COMMAND_TIMEOUT_STOPPED`，最终四轮目标全零，最终 PhysX 平面速度
0.001989 / 0.000788 / 0.000466 m/s。历史 FAIL 与测试中间失败全部保留。

## 3. SLAM 实时性

221 个真实回调，总计 P95 18.061 ms、P99 20.426 ms。在线回环图优化默认
延迟到地图保存。回调间隔 P95 0.245 s。新全场轨迹的 95% 时间匹配未完成，
历史 88.45% 继续作为 FAIL。

## 4. LiDAR 代理

活动 Prim 为 40 线 ROTARY RTX 代理，实测约 9899.675 点/帧，水平覆盖率
82.29%，垂直覆盖率 30.0%。numRaysPerLine A/B 不与实际采样结构线性相关，
未修改安装角。

## 5. 占据地图

历史地图 FREE=304、OCCUPIED=40、UNKNOWN=18856，冻结区域覆盖 22.17%。
本轮修复高度带三维交集、stride=1 和 0.10 m 关键帧体素，聚焦观测密度提升
3.07 倍。全场地 90% 门禁仍 FAIL。

## 6. 多区域建图

三车道候选在 7.071 m 时越过冻结安全边界 y=0.503269 m，立即停止。正式
152 关键帧/215 边地图哈希保持不变。候选地图未晋升。

## 7. 位姿图

历史图代价 0.076693 → 0.064747，ATE 0.257064 → 0.256818 m。
ATE 0.10 m 门禁未通过。新策略将在线图优化推迟到保存，避免回环帧秒级阻塞。

## 8. 相机

1440×1080 原始真实新帧 1.367 Hz，CameraInfo 4.766 Hz；5 Hz 目标 FAIL。
GPU 约 1922 MiB、22%，非显存饱和。瓶颈主要位于大图 GPU/CPU 复制、
Writer 和 DDS 路径。

## 9. 遮挡与动态投影

场景 1：precision 1.0、recall 0.9474、leakage 0。
场景 2：precision 1.0、recall 0.5095、无 TN，跨场景泛化 FAIL。
独立动态像素对应仍 `BLOCKED`。

## 10. RViz 与 TF

实际打开 RViz 并改变云台 yaw/pitch，截图与关节反馈同步变化。11 刚体 TF
全部可查询，strict TF 的 approximate fallback 为 0。

## 11. 最终资源状态

Isaac Sim、RViz、相机监控和本工程 ROS 进程均已停止。最终 GPU 仅 Xorg
占用少量显存，项目状态 `STOPPED`。

## 12. 下一步

1. 重新规划多区域安全路径，先以 0.5 m 安全余量干运行；
2. 修复相机大图 Writer 瓶颈；
3. 继续占据地图全覆盖评价；
4. 完成独立动态投影像素对应；
5. 在安全门禁通过后执行新的 600 秒真实运动长测。
"""
    write(ROOT / "reports/V015_4_FULL_ENGINEERING_REPORT.md", report)
    write(NIGHT / "MORNING_ACCEPTANCE.md", report)
    write(NIGHT / "REPORT_INDEX.md", "# V015.4 Report Index\n\n- `reports/V015_4_FULL_ENGINEERING_REPORT.md`\n- `reports/V015_3_GITHUB_DISASTER_RECOVERY_REPORT.md`\n- `reports/V015_4_TIMEOUT_STOP_AND_SWERVE.md`\n- `reports/V015_4_SLAM_REALTIME_ROOT_CAUSE.md`\n- `reports/V015_4_LIDAR_SCAN_OBSERVABILITY.md`\n- `reports/V015_4_OCCUPANCY_INTEGRATION_ROOT_CAUSE.md`\n- `reports/V015_4_MULTI_REGION_MAPPING.md`\n- `reports/V015_4_POSE_GRAPH_EFFICIENCY_AND_ATE.md`\n- `reports/V015_4_CAMERA_PIPELINE_PROFILE.md`\n- `reports/V015_4_INDEPENDENT_OCCLUSION_VALIDATION.md`\n- `reports/V015_4_DYNAMIC_PROJECTION_VALIDATION.md`\n- `reports/V015_4_RVIZ_AND_TEMPORAL_REGRESSION.md`\n")
    write(NIGHT / "VIDEO_INDEX.md", "# V015.4 Video Index\n\nVideos extracted from the actual sensor stream are not present yet.\n")
    write(NIGHT / "MAP_INDEX.md", "# V015.4 Map Index\n\n- Formal map: `maps/rmul2027_3v3_v015_3/`\n- Rejected candidate: `maps/rmul2027_3v3_v015_4_candidate/`\n")
    write(NIGHT / "BACKUP_INDEX.md", "# Backup Index\n\nV015.3 handoff assets remain in GitHub Release v015.3-handoff.2; source checkpoint is v015.3-handoff.3.\n")
    print(json.dumps({"status": "V015_4_DELIVERY_WRITTEN", "tasks": len(tasks)}))


if __name__ == "__main__":
    main()
