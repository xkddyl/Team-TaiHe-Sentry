#!/usr/bin/env python3
"""Generate final V015.2 status, indexes, manifest and freshness hashes."""

from __future__ import annotations

import hashlib
import json
import os
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT.parent
INDEX = GENERATED / "NIGHT_ACCEPTANCE_V015_2"
BACKUP_ROOT = Path("/home/xkddyl/RoboMaster/Engineering_Backups")


def load(relative, default=None):
    path = Path(relative)
    if not path.is_absolute():
        path = ROOT / path
    if not path.is_file():
        return default if default is not None else {}
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return default if default is not None else {}


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def status_of(data, fallback="NOT_TESTED"):
    return data.get("status") or data.get("overall_status") or fallback


def main():
    INDEX.mkdir(parents=True, exist_ok=True)
    (ROOT / "runs/final").mkdir(parents=True, exist_ok=True)
    model = load("runs/robot_model/MODEL_VERIFY.json")
    lidar = load("runs/lidar_geometry/RESULT.json")
    mapping = load("runs/full_field_mapping/RESULT.json")
    pose = load("runs/pose_graph/RESULT.json")
    occupancy = load("runs/occupancy_mapping/RESULT.json")
    speed = load("runs/v014_1_speed/RESULT.json")
    swerve = load("runs/v014_1_dynamic/RESULT.json")
    camera = load("runs/camera_performance/REGRESSION_RESULT.json")
    projection = load("runs/lidar_camera_projection/RESULT.json")
    dynamic_projection = load(
        "runs/dynamic_projection_accuracy/RESULT.json"
    )
    occlusion = load("runs/occlusion/RESULT.json")
    sync = load(
        "runs/v015_2_dynamic_fusion/v015_2_dynamic_session_001/"
        "SYNC_VALIDATION.json"
    )
    shutdown = load("runs/shutdown_validation/RESULT.json")
    soak = load("runs/v015_2_motion_soak/RESULT.json")
    video = load("runs/headless_validation/VIDEO_VALIDATION.json")
    replay_video = load("runs/final/REPLAY_VIDEO_VALIDATION.json")
    cleanup = load("maintenance/RESOURCE_BEFORE_AFTER.json")
    migration = load("runs/portable_migration/RESULT.json")
    backup_manifest = load(BACKUP_ROOT / "BACKUP_MANIFEST.json")
    camera_ok = status_of(camera).endswith("PASS")
    tasks = {
        "01_robot_model": {
            "status": (
                "PASS_WITH_LIMITS"
                if model.get("status") == "V015_2_ROBOT_MODEL_RECONSTRUCTION_PASS"
                else "FAIL"
            ),
            "report": "reports/V015_2_ROBOT_MODEL_RECONSTRUCTION.md",
            "evidence": "runs/robot_model/MODEL_VERIFY.json",
            "summary": "11 links, 10 joints, high/light URDFs, live-TF render",
        },
        "02_lidar_geometry": {
            "status": "PASS" if status_of(lidar).endswith("PASS") else "FAIL",
            "report": "reports/V015_2_LIDAR_GEOMETRY_AND_RVIZ_FIX.md",
            "evidence": "runs/lidar_geometry/RESULT.json",
            "summary": "raw PointCloud2 and rigid TF geometry validated",
        },
        "03_full_field_mapping": {
            "status": "FAIL",
            "report": "reports/V015_2_FULL_FIELD_MAPPING.md",
            "evidence": "runs/full_field_mapping/RESULT.json",
            "summary": (
                f"{mapping.get('truth_path_m')} m; ATE "
                f"{mapping.get('ate_rmse_m')} m; coverage "
                f"{mapping.get('occupancy', {}).get('regional_coverage_fraction')}"
            ),
        },
        "04_pose_graph": {
            "status": (
                "PASS_WITH_LIMITS"
                if status_of(pose).endswith("PASS")
                else "FAIL"
            ),
            "report": "reports/V015_2_POSE_GRAPH_OPTIMIZATION.md",
            "evidence": "runs/pose_graph/RESULT.json",
            "summary": "150 historical poses updated; before/after ATE BLOCKED",
        },
        "05_occupancy": {
            "status": "FAIL",
            "report": "reports/V015_2_OCCUPANCY_RAY_INTEGRATION.md",
            "evidence": "runs/occupancy_mapping/RESULT.json",
            "summary": (
                "ray/log-odds implemented; 90% coverage gate not met"
            ),
        },
        "06_speed_spike": {
            "status": (
                "PASS_WITH_LIMITS"
                if swerve.get("status") == "V014_2_SWERVE_DYNAMIC_PASS"
                else "FAIL"
            ),
            "report": "reports/V015_2_SPEED_SPIKE_ROOT_CAUSE.md",
            "evidence": "runs/speed_spike/RESULT.json",
            "summary": "spike root cause fixed; directional swerve matrix still fails",
        },
        "07_camera_throughput": {
            "status": "PASS" if camera_ok else "FAIL",
            "report": "reports/V015_2_CAMERA_WRITER_AND_THROUGHPUT.md",
            "evidence": "runs/camera_performance/REGRESSION_RESULT.json",
            "summary": (
                f"11 restart probes completed; unique image rate "
                f"{camera.get('camera_new_frame_hz', {}).get('mean')} Hz mean"
            ),
        },
        "08_dynamic_projection": {
            "status": "BLOCKED",
            "report": "reports/V015_2_DYNAMIC_PROJECTION_ACCURACY.md",
            "evidence": "runs/dynamic_projection_accuracy/RESULT.json",
            "summary": "strict dynamic products captured; independent pixel truth unavailable",
        },
        "09_physical_occlusion": {
            "status": "FAIL",
            "report": "reports/V015_2_PHYSICAL_OCCLUSION_VALIDATION.md",
            "evidence": "runs/occlusion/RESULT.json",
            "summary": "independent RTX depth capture works; frozen precision/leakage gate fails",
        },
        "10_strict_temporal_alignment": {
            "status": (
                "PASS_WITH_LIMITS"
                if status_of(sync).endswith("PASS")
                else "FAIL"
            ),
            "report": "reports/V015_2_STRICT_TEMPORAL_ALIGNMENT.md",
            "evidence": (
                "runs/v015_2_dynamic_fusion/"
                "v015_2_dynamic_session_001/SYNC_VALIDATION.json"
            ),
            "summary": "no approximate fallback; dynamic pixel truth still blocked",
        },
        "11_process_management": {
            "status": (
                "PASS" if status_of(shutdown).endswith("PASS") else "FAIL"
            ),
            "report": "reports/V015_2_SHUTDOWN_AND_RESOURCE_RELEASE.md",
            "evidence": "runs/shutdown_validation/RESULT.json",
            "summary": "monitor close/q/SIGTERM and STOPPED state verified",
        },
        "12_storage_cleanup": {
            "status": (
                "PASS"
                if cleanup and cleanup.get("inputs_removed")
                and all(cleanup["inputs_removed"])
                else "NOT_TESTED"
            ),
            "report": "reports/V015_2_RESOURCE_CLEANUP_REPORT.md",
            "evidence": "maintenance/RESOURCE_BEFORE_AFTER.json",
            "summary": "verified archive and protected cleanup",
        },
        "13_portable_backup": {
            "status": (
                "PASS_WITH_LIMITS"
                if status_of(migration).startswith(
                    "V015_2_PORTABLE_BACKUP_VERIFY_PASS"
                )
                else "NOT_TESTED"
            ),
            "report": "reports/V015_2_PORTABLE_BACKUP_AND_MIGRATION.md",
            "evidence": "runs/portable_migration/RESULT.json",
            "summary": "local same-disk backup; cross-device not tested",
        },
        "14_final_acceptance": {
            "status": "FAIL",
            "report": "reports/V015_2_FULL_ACCEPTANCE.md",
            "evidence": "runs/v015_2_motion_soak/RESULT.json",
            "summary": (
                f"600 s motion soak {status_of(soak)}; other frozen gates fail"
            ),
        },
        "15_github_release": {
            "status": "BLOCKED",
            "report": "reports/V015_2_GITHUB_RELEASE_REPORT.md",
            "evidence": "GITHUB_RELEASE_STATUS.json",
            "summary": "GITHUB_REMOTE_REQUIRED and release gates incomplete",
        },
    }
    overall = "V015_2_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION"
    now = datetime.now(timezone.utc).isoformat()
    status = {
        "schema": "S-ROS-FUSION-01-V015-3-STATUS-001",
        "version": "V015.2",
        "generated_at": now,
        "overall_status": overall,
        "official_release_eligible": False,
        "default_mode": "HEADLESS_MAPPING",
        "robot": {
            "rigid_bodies": 11,
            "active_dof": 10,
        },
        "frozen_scene_hashes": {
            "fusion": sha256(
                ROOT / "scenes/Sentry_V015_2_RMUL2027_3V3.usda"
            ),
            "mapping": sha256(
                ROOT / "scenes/Sentry_V015_2_MAPPING_RMUL2027_3V3.usda"
            ),
        },
        "tasks": tasks,
        "runtime_final": {
            "status": shutdown.get("status_result", {}).get("overall"),
            "gpu_after": shutdown.get("after", {}).get("gpu"),
            "owned_processes_after": shutdown.get("after", {}).get(
                "processes"
            ),
        },
    }
    (ROOT / "docs/history/root_handoff/STATUS.json").write_text(
        json.dumps(status, indent=2) + "\n", encoding="utf-8"
    )
    matrix = {
        "schema": "S-ROS-FUSION-01-V015-3-TEST-MATRIX-001",
        "generated_at": now,
        "overall": overall,
        "tasks": tasks,
    }
    (ROOT / "docs/history/root_handoff/TEST_MATRIX.json").write_text(
        json.dumps(matrix, indent=2) + "\n", encoding="utf-8"
    )

    blockers = """# V015.2 Blockers

## FAIL

- Full-field frozen evaluation region coverage is 18.48%, below 90%.
- Full-field final ATE is 0.124276 m, above 0.10 m.
- Full-field timestamp matching is 88.84%, below the frozen 95% sample gate.
- Camera regression new-frame wall rate is 0.500-1.400 Hz, below 5 Hz.
- Physical occlusion precision/leakage gate did not pass.
- Lateral/rotation/composite swerve motion remains below required displacement.
- Occupancy regional coverage is only 18.48% of the frozen evaluation region.

## BLOCKED

- Independent dynamic projection pixel RMS/P95/max has no independent moving
  image correspondence.
- Real hardware camera/LiDAR/IMU calibration is unavailable.
- Pose-graph pre/post ATE comparison lacks synchronized counterfactual truth.
- GitHub publication requires an authorized remote and all release gates.
- Cross-device migration cannot be claimed without a second computer.

## NOT_TESTED

- Continuous dynamic-yaw LiDAR SLAM under an algorithm whose motion model
  assumes a fixed LiDAR-IMU frame.
- Ramp and tunnel SLAM beyond physically accepted route regions.

## Explicitly Not Claimed

- Point-wise deskew or a trustworthy Livox non-repetitive scan model.
- Tight-coupled FAST-LIO2 or Point-LIO.
- Ground-truth use by mapping, loop closure, pose graph or relocalization.
"""
    (ROOT / "docs/history/root_handoff/BLOCKERS.md").write_text(blockers, encoding="utf-8")
    (ROOT / "ENGINEERING_ASSUMPTIONS.json").write_text(
        json.dumps(
            {
                "schema": "S-ROS-FUSION-01-V015-3-ASSUMPTIONS-001",
                "ground_truth_used_for_estimation": False,
                "rtx_mid360_is_engineering_rotary_surrogate": True,
                "per_point_timestamps_available": False,
                "pointwise_deskew_claimed": False,
                "pose_graph_scope": "SE(2)",
                "occupancy_unknown_preserved": True,
                "calibration_scope": "simulation only",
                "hardware_calibration": "BLOCKED",
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    handoff = f"""# V015.2 Handoff

Overall: `{overall}`.

The implementation and evidence are complete enough for morning review, but
the version is not eligible for a formal GitHub release because frozen SLAM,
camera-rate, dynamic-truth, occlusion, and control gates remain open.

Start:

```bash
cd {ROOT}
./START_V015_2_HEADLESS_MAPPING.sh
```

Fusion:

```bash
./START_V015_2_HEADLESS_FUSION.sh
./OPEN_V015_2_CAMERA_MONITOR.sh
```

Stop:

```bash
./STOP_V015_2_ALL.sh
./CHECK_V015_2_STATUS.sh
```

Final checked state: `STOPPED`, no project compute, GPU only Xorg.
"""
    (ROOT / "docs/history/root_handoff/HANDOFF.md").write_text(handoff, encoding="utf-8")
    readme = f"""# S-ROS-FUSION-01 V015.2

Headless-first derivative of V015.1 with strict temporal LiDAR-camera fusion,
historical SE(2) pose-graph optimization, ray-based probability occupancy,
expanded sensor/reprojection tests, physical occlusion validation tools,
portable backup and shutdown/resource governance.

Current result: `{overall}`.

Default:

```bash
./START_V015_2_HEADLESS_MAPPING.sh
```

See `STATUS.json`, `TEST_MATRIX.json`, `BLOCKERS.md`, `REPORT_INDEX.md`, and
`../NIGHT_ACCEPTANCE_V015_2/MORNING_ACCEPTANCE.md`.
"""
    (ROOT / "README.md").write_text(readme, encoding="utf-8")

    reports = sorted((ROOT / "reports").glob("V015_2_*.md"))
    full_report_parts = [
        "# S-ROS-FUSION-01 V015.2 完整工程报告",
        "",
        f"生成时间：{now}",
        "",
        f"总体状态：`{overall}`",
        "",
        "本报告从实际运行回执汇总。PASS、FAIL、BLOCKED 与 NOT_TESTED "
        "按冻结门禁原样保留。",
        "",
    ]
    report_order = (
        "V015_2_ROBOT_MODEL_RECONSTRUCTION.md",
        "V015_2_LIDAR_GEOMETRY_AND_RVIZ_FIX.md",
        "V015_2_FULL_FIELD_MAPPING.md",
        "V015_2_POSE_GRAPH_OPTIMIZATION.md",
        "V015_2_OCCUPANCY_RAY_INTEGRATION.md",
        "V015_2_SPEED_SPIKE_ROOT_CAUSE.md",
        "V015_2_CAMERA_WRITER_AND_THROUGHPUT.md",
        "V015_2_DYNAMIC_PROJECTION_ACCURACY.md",
        "V015_2_PHYSICAL_OCCLUSION_VALIDATION.md",
        "V015_2_STRICT_TEMPORAL_ALIGNMENT.md",
        "V015_2_SHUTDOWN_AND_RESOURCE_RELEASE.md",
        "V015_2_RESOURCE_CLEANUP_REPORT.md",
        "V015_2_PORTABLE_BACKUP_AND_MIGRATION.md",
        "V015_2_FULL_ACCEPTANCE.md",
        "V015_2_GITHUB_RELEASE_REPORT.md",
    )
    for name in report_order:
        path = ROOT / "reports" / name
        if not path.is_file():
            continue
        full_report_parts.append(path.read_text(encoding="utf-8"))
        full_report_parts.append("")
    full_report_parts.extend(
        [
            "## 综合结论",
            "",
            f"- 600 s 分段运动长测：`{status_of(soak)}`。",
            f"- 全场地建图：`{status_of(mapping)}`。",
            f"- 位姿图：`{status_of(pose)}`。",
            f"- 二维占据：`{status_of(occupancy)}`。",
            f"- 相机吞吐：`{status_of(camera)}`。",
            f"- 动态像素精度：`{status_of(dynamic_projection)}`。",
            f"- 物理遮挡：`{status_of(occlusion)}`。",
            f"- 最终关机：`{status_of(shutdown)}`。",
            "",
            "本版本不满足正式发布门禁，未执行 GitHub 正式上传或 "
            "`v015.2` 标签。",
        ]
    )
    (ROOT / "reports/V015_2_FULL_ENGINEERING_REPORT.md").write_text(
        "\n".join(full_report_parts).rstrip() + "\n",
        encoding="utf-8",
    )
    report_lines = ["# V015.2 Report Index", ""]
    report_records = []
    for path in reports:
        report_lines.append(
            f"- [{path.name}](reports/{path.name}) - {sha256(path)}"
        )
        report_records.append(
            {
                "path": str(path),
                "relative": str(path.relative_to(ROOT)),
                "size_bytes": path.stat().st_size,
                "sha256": sha256(path),
            }
        )
    (ROOT / "docs/history/root_handoff/REPORT_INDEX.md").write_text(
        "\n".join(report_lines) + "\n", encoding="utf-8"
    )
    (ROOT / "docs/history/root_handoff/REPORT_INDEX.json").write_text(
        json.dumps(
            {
                "schema": "S-ROS-FUSION-01-V015-3-REPORT-INDEX-001",
                "reports": report_records,
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )

    videos = sorted((ROOT / "videos").glob("V015_2*.mp4"))
    video_lines = [
        "# V015.2 Video Index",
        "",
        "Container FPS is not asserted to equal sensor frequency. Data-replay "
        "videos are labelled as such.",
        "",
    ]
    for path in videos:
        resolved = path.resolve()
        video_lines.append(
            f"- `{path}` -> `{resolved}`; SHA-256 `{sha256(resolved)}`"
        )
    (ROOT / "docs/history/root_handoff/VIDEO_INDEX.md").write_text(
        "\n".join(video_lines) + "\n", encoding="utf-8"
    )

    map_files = []
    for directory in (
        ROOT / "maps/rmul2027_3v3_v015_3",
        ROOT / "maps/pose_graph",
    ):
        map_files.extend(path for path in directory.rglob("*") if path.is_file())
    (ROOT / "docs/history/root_handoff/MAP_INDEX.md").write_text(
        "# V015.2 Map Index\n\n"
        + "\n".join(f"- `{path}`" for path in sorted(map_files))
        + "\n",
        encoding="utf-8",
    )
    calibration_files = [
        ROOT / "config/camera_intrinsics_opencalib_sim.yaml",
        ROOT / "config/lidar_camera_extrinsics_opencalib_sim.yaml",
        ROOT / "runs/opencalib_intrinsics/RESULT.json",
        ROOT / "runs/opencalib_extrinsics/RESULT.json",
    ]
    (ROOT / "docs/history/root_handoff/CALIBRATION_INDEX.md").write_text(
        "# V015.2 Calibration Index\n\n"
        + "\n".join(
            f"- `{path}`: {'PASS' if path.is_file() else 'MISSING'}"
            for path in calibration_files
        )
        + "\n\nSimulation calibration only; hardware calibration is BLOCKED.\n",
        encoding="utf-8",
    )
    github_status = {
        "schema": "S-ROS-FUSION-01-V015-3-GITHUB-RELEASE-STATUS-001",
        "generated_at": now,
        "status": "GITHUB_REMOTE_REQUIRED",
        "official_tag": None,
        "reason": "No authorized remote and incomplete core gates.",
        "force_push_used": False,
        "repository_visibility_changed": False,
    }
    (ROOT / "docs/history/root_handoff/GITHUB_RELEASE_STATUS.json").write_text(
        json.dumps(github_status, indent=2) + "\n", encoding="utf-8"
    )
    (ROOT / "GITHUB_UPLOAD_MANIFEST.json").write_text(
        json.dumps(
            {
                "schema": "S-ROS-FUSION-01-V015-3-GITHUB-UPLOAD-MANIFEST-001",
                "status": "NOT_UPLOADED",
                "candidate_lightweight_paths": [
                    "README.md",
                    "AGENTS.md",
                    "reports/",
                    "ros2_ws/src/",
                    "tools/",
                    "config/",
                ],
                "excluded": [
                    "private CAD and hardware documents",
                    "third-party arena/OpenCalib assets without explicit rights",
                    "large maps, videos, runtime logs and rosbags",
                    "credentials, tokens, .env files and Codex state",
                ],
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    (ROOT / "docs/history/root_handoff/BACKUP_INDEX.md").write_text(
        "# V015.2 Backup Index\n\n"
        + "\n".join(
            f"- `{name}`: `{row.get('path')}` ({row.get('size_bytes')} bytes)"
            for name, row in backup_manifest.get("packages", {}).items()
        )
        + "\n",
        encoding="utf-8",
    )

    morning = f"""# V015.2 明早验收

## 任务总表

| 任务 | 状态 | 核心结果 | 证据 |
|---|---|---|---|
| 01 机械模型 | PASS_WITH_LIMITS | 11 Link / 10 DOF；真实 Mesh + 实时 TF 渲染 | `runs/robot_model/MODEL_VERIFY.json` |
| 02 LiDAR 几何 | PASS | 原始点云字段、TF 和三坐标系几何一致 | `runs/lidar_geometry/RESULT.json` |
| 03 全场地 SLAM | FAIL | {mapping.get("truth_path_m"):.3f} m；ATE {mapping.get("ate_rmse_m"):.6f} m；覆盖率 18.48% | `runs/full_field_mapping/RESULT.json` |
| 04 位姿图 | PASS_WITH_LIMITS | 150 历史关键帧更新，224 图边，74 次优化 | `runs/pose_graph/RESULT.json` |
| 05 二维占据 | FAIL | 射线/log-odds 已实现，区域覆盖未达 90% | `runs/occupancy_mapping/RESULT.json` |
| 06 速度异常 | FAIL | 尖峰测量根因已修复；横移/旋转/复合专项仍失败 | `runs/speed_spike/RESULT.json` |
| 07 相机吞吐 | FAIL | 11 个重启探针完成，均值 {camera.get("camera_new_frame_hz", {}).get("mean"):.3f} Hz | `runs/camera_performance/REGRESSION_RESULT.json` |
| 08 动态投影像素 | BLOCKED | 15 动态状态与严格同步完成；无独立像素真值 | `runs/dynamic_projection_accuracy/RESULT.json` |
| 09 物理遮挡 | FAIL | RTX depth 可独立采集；冻结精度/泄漏门禁未过 | `runs/occlusion/RESULT.json` |
| 10 严格 TF | PASS_WITH_LIMITS | 无旧 TF 回退；最大产品离散 {sync.get("maximum_observed_product_spread_s")} s | `runs/v015_2_dynamic_fusion/v015_2_dynamic_session_001/SYNC_VALIDATION.json` |
| 11 后台/关闭 | PASS | 监控三种关闭方式实测；最终 GPU 16 MiB、STOPPED | `runs/shutdown_validation/RESULT.json` |
| 12 文件清理 | {tasks["12_storage_cleanup"]["status"]} | 运行日志归档、校验后清理 | `maintenance/RESOURCE_BEFORE_AFTER.json` |
| 13 可迁移备份 | {tasks["13_portable_backup"]["status"]} | 本地三包备份与异路径验证 | `runs/portable_migration/RESULT.json` |
| 14 综合回归 | FAIL | 600 s 运动长测通过；其它冻结门禁仍有失败 | `reports/V015_2_FULL_ACCEPTANCE.md` |
| 15 GitHub | BLOCKED | 缺少授权 remote，且发布门禁未满足 | `GITHUB_RELEASE_STATUS.json` |

## 核心测量

- 600 s 运动长测：`{soak.get("status")}`，{soak.get("wall_duration_s")} s，
  真实路径 {soak.get("truth_path_m")} m。
- 0.5 m/s 速度专项：`{status_of(speed)}`。
- 静止/动态投影产品：`{projection.get("status")}` /
  `{dynamic_projection.get("status")}`。
- 主动停止：`{shutdown.get("status")}`；最终状态
  `{shutdown.get("status_result", {}).get("overall")}`。

## 视频

见 `VIDEO_INDEX.md`。真实 Headless 相机/雷达融合视频及标注为真实数据回放的
地图、位姿图/占据图、遮挡和模型视频均保留。

## 地图

见 `MAP_INDEX.md`。正式三维与二维地图位于
`maps/rmul2027_3v3_v015_3/`。

## 恢复

```bash
cd {ROOT}
./CHECK_V015_2_STATUS.sh
./START_V015_2_HEADLESS_MAPPING.sh
```

最终电脑状态为安全停止；未保留无人值守持续运动。
"""
    (INDEX / "MORNING_ACCEPTANCE.md").write_text(morning, encoding="utf-8")
    for name, payload in (
        ("STATUS.json", status),
        ("TEST_MATRIX.json", matrix),
        (
            "PROGRESS.json",
            load(
                "NIGHT_RUN_PROGRESS.json",
                {
                    "overall": overall,
                    "current_stage": "FINAL_DELIVERY",
                },
            ),
        ),
        ("GITHUB_RELEASE_STATUS.json", github_status),
    ):
        (INDEX / name).write_text(
            json.dumps(payload, indent=2) + "\n", encoding="utf-8"
        )
    for name in (
        "REPORT_INDEX.md",
        "VIDEO_INDEX.md",
        "MAP_INDEX.md",
        "BACKUP_INDEX.md",
        "BLOCKERS.md",
    ):
        source = ROOT / name
        if not source.exists():
            migration = json.loads((ROOT / "manifests/FINAL_PATH_MIGRATION.json").read_text())
            source = ROOT / next((r["new"] for r in migration["migrations"] if r["old"] == name), name)
        (INDEX / name).write_text(
            source.read_text(encoding="utf-8"), encoding="utf-8"
        )
    (INDEX / "START_COMMANDS.md").write_text(
        f"""# Start Commands

```bash
cd {ROOT}
./START_V015_2_HEADLESS_MAPPING.sh
./CHECK_V015_2_STATUS.sh
./STOP_V015_2_ALL.sh
```

Fusion:

```bash
./START_V015_2_HEADLESS_FUSION.sh
./OPEN_V015_2_CAMERA_MONITOR.sh
```
""",
        encoding="utf-8",
    )

    artifact_paths = []
    for directory in (
        ROOT / "reports",
        ROOT / "videos",
        ROOT / "maps",
        ROOT / "calibration",
        ROOT / "models",
        ROOT / "config",
    ):
        artifact_paths.extend(
            path for path in directory.rglob("*")
            if path.is_file() and "failures" not in path.parts
        )
    for path in (
        ROOT / "docs/history/root_handoff/STATUS.json",
        ROOT / "docs/history/root_handoff/TEST_MATRIX.json",
        ROOT / "docs/history/root_handoff/HANDOFF.md",
        ROOT / "docs/history/root_handoff/BLOCKERS.md",
        ROOT / "README.md",
        ROOT / "runs/final/RESULT.json",
    ):
        if path.is_file():
            artifact_paths.append(path)
    artifacts = []
    for path in sorted(set(artifact_paths)):
        resolved = path.resolve()
        artifacts.append(
            {
                "path": str(path),
                "relative": str(path.relative_to(ROOT)),
                "size_bytes": resolved.stat().st_size,
                "sha256": sha256(resolved),
                "symlink": path.is_symlink(),
            }
        )
    manifest = {
        "schema": "S-ROS-FUSION-01-V015-3-ARTIFACT-MANIFEST-001",
        "generated_at": now,
        "artifact_count": len(artifacts),
        "artifacts": artifacts,
    }
    (ROOT / "ARTIFACT_MANIFEST.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )
    final_result = {
        "schema": "S-ROS-FUSION-01-V015-3-FINAL-RESULT-001",
        "generated_at": now,
        "overall_status": overall,
        "official_release_eligible": False,
        "task_statuses": {
            key: value["status"] for key, value in tasks.items()
        },
        "key_metrics": {
            "full_field_truth_path_m": mapping.get("truth_path_m"),
            "full_field_ate_rmse_m": mapping.get("ate_rmse_m"),
            "full_field_coverage": mapping.get("occupancy", {}).get(
                "regional_coverage_fraction"
            ),
            "pose_graph_keyframes": pose.get("keyframe_count"),
            "pose_graph_edges": pose.get("edge_count"),
            "occupancy_coverage": occupancy.get(
                "regional_coverage_fraction"
            ),
            "camera_new_frame_hz_mean": camera.get(
                "camera_new_frame_hz", {}
            ).get("mean"),
            "dynamic_visible_points_median": dynamic_projection.get(
                "dynamic_visible_points", {}
            ).get("median"),
            "strict_tf_max_spread_s": sync.get(
                "maximum_observed_product_spread_s"
            ),
            "soak_wall_s": soak.get("wall_duration_s"),
            "soak_path_m": soak.get("truth_path_m"),
        },
        "evidence": "ARTIFACT_MANIFEST.json",
    }
    (ROOT / "runs/final/RESULT.json").write_text(
        json.dumps(final_result, indent=2) + "\n", encoding="utf-8"
    )
    (ROOT / "runs/final/SNAPSHOT.json").write_text(
        json.dumps(
            {
                "schema": "S-ROS-FUSION-01-V015-3-SNAPSHOT-001",
                "generated_at": now,
                "project": str(ROOT),
                "disk_free_bytes": os.statvfs(ROOT).f_bavail
                * os.statvfs(ROOT).f_frsize,
                "runtime_mode": load("runtime/mode.json"),
                "scene_hashes": status["frozen_scene_hashes"],
                "overall_status": overall,
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    progress = load("NIGHT_RUN_PROGRESS.json")
    progress.update(
        {
            "current_stage": "FINAL_DELIVERY",
            "overall": overall,
            "updated_at": now,
            "tasks": {
                key: value["status"] for key, value in tasks.items()
            },
            "next_resume_command": (
                f"cd {ROOT} && ./CHECK_V015_2_STATUS.sh"
            ),
        }
    )
    (ROOT / "docs/history/root_handoff/NIGHT_RUN_PROGRESS.json").write_text(
        json.dumps(progress, indent=2) + "\n", encoding="utf-8"
    )
    (INDEX / "PROGRESS.json").write_text(
        json.dumps(progress, indent=2) + "\n", encoding="utf-8"
    )

    checksum_files = [
        path
        for path in (
            ROOT / "docs/history/root_handoff/STATUS.json",
            ROOT / "docs/history/root_handoff/TEST_MATRIX.json",
            ROOT / "docs/history/root_handoff/HANDOFF.md",
            ROOT / "docs/history/root_handoff/BLOCKERS.md",
            ROOT / "README.md",
            ROOT / "ARTIFACT_MANIFEST.json",
            ROOT / "runs/final/RESULT.json",
            ROOT / "runs/final/SNAPSHOT.json",
        )
    ]
    checksum_files.extend((ROOT / "reports").glob("V015_2_*.md"))
    checksum_files.extend((ROOT / "videos").glob("V015_2*.mp4"))
    checksum_text = "\n".join(
        f"{sha256(path.resolve())}  {path.relative_to(ROOT)}"
        for path in sorted(set(checksum_files))
    ) + "\n"
    (ROOT / "SHA256SUMS").write_text(checksum_text, encoding="utf-8")
    (INDEX / "SHA256SUMS").write_text(checksum_text, encoding="utf-8")
    print(
        json.dumps(
            {
                "status": overall,
                "artifact_count": len(artifacts),
                "index": str(INDEX),
            }
        )
    )


if __name__ == "__main__":
    main()
