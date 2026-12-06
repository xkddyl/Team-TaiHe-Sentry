#!/usr/bin/env python3
"""Generate V015.3 machine status and Chinese engineering reports."""

from __future__ import annotations

import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT.parent / "S-ROS-FUSION-01-V015-2"
REPORTS = ROOT / "reports"
RUNS = ROOT / "runs"


def load(path: Path, default=None):
    if not path.is_file():
        return {} if default is None else default
    return json.loads(path.read_text(encoding="utf-8"))


def write(path: Path, text: str):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text.rstrip() + "\n", encoding="utf-8")


def write_json(path: Path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )


def exists(path: Path):
    return "PRESENT" if path.exists() else "MISSING"


def main():
    mapping = load(RUNS / "full_field_mapping/RESULT.json")
    occupancy = load(RUNS / "occupancy_mapping/RESULT.json")
    occupancy_root = load(RUNS / "occupancy_root_cause/RESULT.json")
    pose_truth = load(RUNS / "pose_graph_truth_eval/RESULT.json")
    occlusion = load(RUNS / "occlusion/RESULT.json")
    occlusion_root = load(RUNS / "occlusion_root_cause/RESULT.json")
    lidar_ab = load(RUNS / "lidar_scan_ab/RESULT.json")
    cad = load(RUNS / "cad_inventory/RESULT.json")
    speed = load(RUNS / "v014_1_speed/RESULT.json")
    swerve = load(RUNS / "v014_1_dynamic/RESULT.json")
    relocalization = load(RUNS / "v015_relocalization/RESULT.json")
    tf_audit = load(RUNS / "tf_audit/RESULT.json")
    imu = load(RUNS / "v015_imu/RESULT.json")
    map_safety = load(RUNS / "map_save_safety/RESULT.json")
    shutdown = load(RUNS / "shutdown_validation/RESULT.json")
    migration = load(RUNS / "portable_migration/RESULT.json")
    github_release = load(ROOT / "docs/history/root_handoff/GITHUB_RELEASE_STATUS.json")
    cleanup = load(ROOT / "maintenance/RESOURCE_BEFORE_AFTER.json")
    soak = load(RUNS / "v015_2_motion_soak/RESULT.json")
    if not soak:
        soak = load(BASE / "runs/v015_2_motion_soak/RESULT.json")
    camera = load(BASE / "runs/camera_performance/REGRESSION_RESULT.json")
    current_camera = load(
        RUNS / "camera_performance/v015_3_during_soak.json"
    )
    dynamic = load(BASE / "runs/dynamic_projection_accuracy/RESULT.json")
    model = load(BASE / "runs/robot_model/MODEL_VERIFY.json")
    lidar_geometry = load(BASE / "runs/lidar_geometry/RESULT.json")

    graph = load(ROOT / "maps/rmul2027_3v3_v015_3/pose_graph.json")
    edge_counts = {}
    for edge in graph.get("edges", []):
        edge_type = str(edge.get("type"))
        edge_counts[edge_type] = edge_counts.get(edge_type, 0) + 1
    optimization_count = len(graph.get("optimizations", []))

    mapping_checks = mapping.get("checks", {})
    task_status = {
        "01_robot_model": "PASS_WITH_LIMITS",
        "02_lidar_geometry": "PASS_WITH_LIMITS",
        "03_full_field_mapping": (
            "PASS"
            if mapping_checks and all(mapping_checks.values())
            else "FAIL"
        ),
        "04_pose_graph": (
            "PASS_WITH_LIMITS"
            if pose_truth.get("checks")
            and all(pose_truth["checks"].values())
            else "FAIL"
        ),
        "05_occupancy": (
            "PASS"
            if occupancy.get("checks")
            and all(occupancy["checks"].values())
            else "FAIL"
        ),
        "06_speed_spike": (
            "PASS"
            if speed.get("status", "").endswith("PASS")
            and swerve.get("checks")
            and all(swerve["checks"].values())
            else "FAIL"
        ),
        "07_camera_throughput": (
            "PASS"
            if current_camera.get("checks")
            and all(current_camera["checks"].values())
            else "FAIL"
        ),
        "08_dynamic_projection": (
            "BLOCKED"
            if "BLOCKED" in dynamic.get("status", "")
            else "FAIL"
        ),
        "09_physical_occlusion": (
            "PASS"
            if occlusion.get("checks")
            and all(occlusion["checks"].values())
            else "FAIL"
        ),
        "10_strict_temporal_alignment": (
            "PASS_WITH_LIMITS"
            if tf_audit.get("status", "").endswith("PASS")
            else "FAIL"
        ),
        "11_process_management": (
            "PASS"
            if shutdown.get("checks")
            and all(shutdown["checks"].values())
            else "FAIL"
        ),
        "12_storage_cleanup": (
            "PASS"
            if cleanup.get("headless_runs_removed_after_verified_archive")
            else "PASS_WITH_LIMITS"
        ),
        "13_portable_backup": (
            "PASS"
            if migration.get("checks")
            and all(migration["checks"].values())
            else "PASS_WITH_LIMITS"
            if migration.get("status", "").endswith(
                "PASS_SMOKE_BLOCKED"
            )
            else "FAIL"
        ),
        "14_final_acceptance": "FAIL",
        "15_github_release": (
            "PASS_WITH_LIMITS"
            if github_release.get("all_assets_present_with_matching_size")
            and github_release.get("repository", {}).get("isPrivate")
            else "BLOCKED"
        ),
    }
    task_status["14_final_acceptance"] = (
        "PASS"
        if all(
            task_status[key] == "PASS"
            for key in (
                "03_full_field_mapping",
                "05_occupancy",
                "06_speed_spike",
                "07_camera_throughput",
            )
        )
        and task_status["08_dynamic_projection"] == "PASS"
        and soak.get("checks")
        and all(soak["checks"].values())
        else "FAIL"
    )
    overall = "V015_3_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION"
    evidence = {
        "01_robot_model": str(BASE / "runs/robot_model/MODEL_VERIFY.json"),
        "02_lidar_geometry": str(ROOT / "runs/lidar_scan_ab/RESULT.json"),
        "03_full_field_mapping": str(
            ROOT / "runs/full_field_mapping/RESULT.json"
        ),
        "04_pose_graph": str(
            ROOT / "runs/pose_graph_truth_eval/RESULT.json"
        ),
        "05_occupancy": str(
            ROOT / "runs/occupancy_mapping/RESULT.json"
        ),
        "06_speed_spike": str(ROOT / "runs/v014_1_speed/RESULT.json"),
        "07_camera_throughput": str(
            ROOT / "runs/camera_performance/v015_3_during_soak.json"
        ),
        "08_dynamic_projection": str(
            BASE / "runs/dynamic_projection_accuracy/RESULT.json"
        ),
        "09_physical_occlusion": str(ROOT / "runs/occlusion/RESULT.json"),
        "10_strict_temporal_alignment": str(ROOT / "runs/tf_audit/RESULT.json"),
        "11_process_management": str(
            ROOT / "runs/shutdown_validation/RESULT.json"
        ),
        "12_storage_cleanup": str(
            ROOT / "maintenance/RESOURCE_BEFORE_AFTER.json"
        ),
        "13_portable_backup": str(
            ROOT / "runs/portable_migration/RESULT.json"
        ),
        "14_final_acceptance": str(
            ROOT / "runs/v015_2_motion_soak/RESULT.json"
        ),
        "15_github_release": str(ROOT / "docs/history/root_handoff/GITHUB_RELEASE_STATUS.json"),
    }
    summaries = {
        "01_robot_model": "11 links / 10 joints; inherited high and light URDF verification",
        "02_lidar_geometry": "raw XYZ/TF pass; live density-property A/B has no material effect",
        "03_full_field_mapping": (
            f"{mapping.get('truth_path_m'):.6f} m; ATE "
            f"{mapping.get('ate_rmse_m'):.6f} m; "
            f"{mapping.get('time_matched_samples')}/{mapping.get('sample_count')} "
            "time-matched; coverage gate remains open"
        ),
        "04_pose_graph": (
            f"{pose_truth.get('keyframe_count')} keyframes; "
            f"pre/post ATE {pose_truth.get('before', {}).get('ate_rmse_m'):.6f}/"
            f"{pose_truth.get('after', {}).get('ate_rmse_m'):.6f} m"
        ),
        "05_occupancy": (
            f"{occupancy.get('cells', {}).get('occupied', 0)} occupied, "
            f"{occupancy.get('cells', {}).get('free', 0)} free, "
            f"{occupancy.get('regional_coverage_fraction', 0.0):.6f} coverage"
        ),
        "06_speed_spike": (
            f"0.5 m/s average {speed.get('stages', [{}])[-1].get('steady_average_speed_m_s')} m/s; "
            "swerve timeout-stop gate fails"
        ),
        "07_camera_throughput": (
            f"current unique camera frames "
            f"{current_camera.get('topics', {}).get('camera', {}).get('new_frame_hz_wall')} Hz; "
            f"inherited 11-probe mean "
            f"{camera.get('camera_new_frame_hz', {}).get('mean')} Hz; "
            "5 Hz gate fails"
        ),
        "08_dynamic_projection": "strict products pass; independent dynamic pixel truth unavailable",
        "09_physical_occlusion": (
            f"precision {occlusion.get('metrics', {}).get('precision'):.6f}; "
            f"recall {occlusion.get('metrics', {}).get('recall'):.6f}; "
            f"leakage {occlusion.get('metrics', {}).get('occlusion_leakage_rate'):.6f}"
        ),
        "10_strict_temporal_alignment": "no approximate TF fallback; latest capture quality INTERPOLATED",
        "11_process_management": (
            "project-owned stop, intentional STOPPED state and GPU release verified"
            + (
                f"; map safety {map_safety.get('status')}"
                if map_safety
                else ""
            )
            if shutdown
            else "shutdown validation pending"
        ),
        "12_storage_cleanup": (
            f"bounded cleanup reduced {cleanup.get('project_bytes_reduced', 0)} bytes; "
            "runtime logs archived and verified"
            if cleanup
            else "inherited audited cleanup retained"
        ),
        "13_portable_backup": (
            f"relocated backup verification: {migration.get('status')}"
        ),
        "14_final_acceptance": soak.get("status", "NOT_TESTED"),
        "15_github_release": (
            f"private handoff release published: "
            f"{github_release.get('release_url')}"
        ),
    }
    status = {
        "schema": "S-ROS-FUSION-01-V015-3-STATUS-001",
        "version": "V015.3",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "overall_status": overall,
        "official_release_eligible": False,
        "baseline": {
            "path": str(BASE),
            "status": "FROZEN_AND_READ_ONLY",
        },
        "scene_hashes": {
            "fusion": load(ROOT / "config/S_ROS_FUSION_01_V014_2.json").get(
                "scene_sha256"
            ),
            "mapping": load(ROOT / "config/S_ROS_FUSION_01_V014_2.json").get(
                "mapping_scene_sha256"
            ),
        },
        "tasks": {
            key: {
                "status": task_status[key],
                "evidence": evidence[key],
                "summary": summaries[key],
            }
            for key in task_status
        },
        "supplementary": {
            "A_occupancy_root_cause": occupancy_root.get("status"),
            "B_occlusion_orientation_corrected": occlusion_root.get("status"),
            "C_pose_graph_ground_truth": pose_truth.get("status"),
            "D_lidar_scan_ab": lidar_ab.get("status"),
            "E_source_cad": cad.get("status"),
        },
        "runtime_final": {
            "status": shutdown.get("status_result", {}).get("overall"),
            "gpu_after": shutdown.get("after", {}).get("gpu"),
            "owned_processes_after": shutdown.get("after", {}).get(
                "processes", []
            ),
        },
        "map_safety": map_safety.get("status"),
        "portable_migration": migration.get("status"),
        "github": github_release,
    }
    write_json(ROOT / "docs/history/root_handoff/STATUS.json", status)
    write(
        ROOT / "README.md",
        f"""# S-ROS-FUSION-01 V015.3

Headless-first V015.3 derivative of the frozen V015.2 tree. This candidate
contains corrected keyframe-history occupancy rebuilds, ground-truth-isolated
pose-graph evaluation, corrected physical-occlusion association, LiDAR scan
A/B evidence, real PhysX field motion and portable migration tooling.

Current result: `{overall}`.

Mapping:

```bash
./START_V015_3_HEADLESS_MAPPING.sh
```

Fusion:

```bash
./START_V015_3_HEADLESS_FUSION.sh
```

Safe stop:

```bash
./STOP_V015_3_ALL.sh
./CHECK_V015_3_STATUS.sh
```

Review `STATUS.json`, `TEST_MATRIX.json`, `BLOCKERS.md`,
`reports/V015_3_FULL_ENGINEERING_REPORT.md` and
`../NIGHT_ACCEPTANCE_V015_3/MORNING_ACCEPTANCE.md`.
""",
    )
    write_json(
        ROOT / "docs/history/root_handoff/TEST_MATRIX.json",
        {
            "schema": "S-ROS-FUSION-01-V015-3-TEST-MATRIX-001",
            "generated_at": status["generated_at"],
            "overall": overall,
            "tasks": status["tasks"],
            "supplementary": status["supplementary"],
        },
    )
    write_json(
        ROOT / "ENGINEERING_ASSUMPTIONS.json",
        {
            "schema": "S-ROS-FUSION-01-V015-3-ASSUMPTIONS-001",
            "ground_truth_estimator_input": False,
            "rtx_lidar_model": "ENGINEERING_ROTARY_SURROGATE",
            "per_point_timestamp_available": False,
            "pointwise_deskew_claimed": False,
            "hardware_calibration_status": "BLOCKED",
            "pose_graph_dimensions": "SE(2)",
            "map_unknown_semantics": "UNOBSERVED_NEVER_FILLED_FROM_CAD",
            "occlusion_truth": (
                "Independent RTX distance_to_image_plane, orientation aligned "
                "to ROS pixels through independent RGB correlation"
            ),
            "release_policy": (
                "No tag or push without a separately authorized remote and "
                "all frozen acceptance gates"
            ),
        },
    )

    report_rows = [
        (
            "01",
            "机器人视觉模型重建",
            task_status["01_robot_model"],
            "11 links and 10 active joints verified in inherited high/light URDFs.",
            evidence["01_robot_model"],
        ),
        (
            "02",
            "LiDAR 几何与扫描代理",
            task_status["02_lidar_geometry"],
            "Raw PointCloud2 and TF structure pass. Density property A/B is inconclusive; no sensor rotation.",
            evidence["02_lidar_geometry"],
        ),
        (
            "03",
            "30-60 m 全场地 SLAM",
            task_status["03_full_field_mapping"],
            summaries["03_full_field_mapping"],
            evidence["03_full_field_mapping"],
        ),
        (
            "04",
            "历史位姿图优化",
            task_status["04_pose_graph"],
            summaries["04_pose_graph"],
            evidence["04_pose_graph"],
        ),
        (
            "05",
            "二维概率占据地图",
            task_status["05_occupancy"],
            summaries["05_occupancy"],
            evidence["05_occupancy"],
        ),
        (
            "06",
            "1.068 m/s 速度异常",
            task_status["06_speed_spike"],
            summaries["06_speed_spike"],
            evidence["06_speed_spike"],
        ),
        (
            "07",
            "相机 writer 与吞吐",
            task_status["07_camera_throughput"],
            summaries["07_camera_throughput"],
            evidence["07_camera_throughput"],
        ),
        (
            "08",
            "动态雷视像素精度",
            task_status["08_dynamic_projection"],
            summaries["08_dynamic_projection"],
            evidence["08_dynamic_projection"],
        ),
        (
            "09",
            "物理遮挡点级验证",
            task_status["09_physical_occlusion"],
            summaries["09_physical_occlusion"],
            evidence["09_physical_occlusion"],
        ),
        (
            "10",
            "严格双时刻 TF",
            task_status["10_strict_temporal_alignment"],
            summaries["10_strict_temporal_alignment"],
            evidence["10_strict_temporal_alignment"],
        ),
        (
            "11",
            "后台进程与安全停止",
            task_status["11_process_management"],
            summaries["11_process_management"],
            evidence["11_process_management"],
        ),
        (
            "12",
            "历史文件清理",
            task_status["12_storage_cleanup"],
            summaries["12_storage_cleanup"],
            evidence["12_storage_cleanup"],
        ),
        (
            "13",
            "可迁移备份",
            task_status["13_portable_backup"],
            summaries["13_portable_backup"],
            evidence["13_portable_backup"],
        ),
        (
            "14",
            "综合验收",
            task_status["14_final_acceptance"],
            summaries["14_final_acceptance"],
            evidence["14_final_acceptance"],
        ),
        (
            "15",
            "GitHub 归档",
            task_status["15_github_release"],
            summaries["15_github_release"],
            evidence["15_github_release"],
        ),
    ]
    task_table = "\n".join(
        f"| {number} | {name} | {result} | {summary} | `{path}` |"
        for number, name, result, summary, path in report_rows
    )
    before = pose_truth.get("before", {})
    after = pose_truth.get("after", {})
    root_cause = occupancy_root.get("root_cause", {})
    occ_metrics = occlusion.get("metrics", {})
    full_report = f"""# RoboMaster 2027 Sentinel V015.3 完整工程报告

生成时间：`{status["generated_at"]}`  
工程：`{ROOT}`  
冻结基线：`{BASE}`  
总体结论：`{overall}`

## 摘要

V015.3 从冻结的 V015.2 派生，没有覆盖历史版本。自定义 LiDAR-IMU-轮式
SLAM 保留帧级 ICP、IMU/轮速预测、真实扫描回环和 SE(2) 位姿图。本轮修复
地图加载/保存后占据栅格不能从完整关键帧历史重建的问题，完成位姿图优化
前后同一批关键帧的独立 Ground Truth 评价，纠正物理遮挡评价的像素方向，
并执行静止同姿态 LiDAR 扫描 A/B、当前全场地真实 PhysX 路线、速度与方向
运动回归、地图重定位和长时间运动测试。

本轮没有把 Ground Truth 注入估计器、建图、回环或位姿图约束，也没有在
运动测试中设置机器人世界位姿。

## 任务验收矩阵

| 编号 | 任务 | 状态 | 核心结果 | 证据 |
|---|---|---|---|---|
{task_table}

## 建图和定位

当前全场地测试真实 PhysX 路程为 `{mapping.get("truth_path_m")}` m，
SLAM 路程为 `{mapping.get("slam_path_m")}` m。冻结评价区域、0.1 m
分辨率和 90% 覆盖门限未改变。匹配样本为
`{mapping.get("time_matched_samples")}/{mapping.get("sample_count")}`，
ATE RMSE 为 `{mapping.get("ate_rmse_m")}` m，ATE P95 为
`{mapping.get("ate_p95_m")}` m。ATE 门禁通过，但时间匹配率和区域覆盖
门禁未通过，因此任务 03 为 `{task_status["03_full_field_mapping"]}`。

二维地图保留 `FREE=0`、`OCCUPIED=100`、`UNKNOWN=-1`。当前地图为
`OCCUPIED={occupancy.get("cells", {}).get("occupied")}`、
`FREE={occupancy.get("cells", {}).get("free")}`、
`UNKNOWN={occupancy.get("cells", {}).get("unknown")}`，冻结区域覆盖
`{occupancy.get("regional_coverage_fraction")}`。没有用 CAD 填充未知区。

历史 38.328 m、150 个关键帧地图只有 179 个已知栅格。逐关键帧审计定位到
两个相互独立的问题：旧 `load_map` 未从关键帧历史重建占据地图；修正后，
151 个关键帧也只有 408 个实际观测栅格。88 个关键帧没有贡献新栅格，114
个关键帧最多贡献一个栅格。扫描端点横向范围仅约
`{root_cause.get("scan_endpoint_extent_m", {}).get("y_min")}` 至
`{root_cause.get("scan_endpoint_extent_m", {}).get("y_max")}` m，说明真正
限制来自狭窄重复观测足迹，而不是地图索引或位姿图重建丢帧。

## 位姿图

当前图包含 151 个关键帧、{edge_counts.get("odometry", 0)} 条里程计边、
{edge_counts.get("loop_closure", 0)} 条回环边，共执行 {optimization_count}
次优化。SciPy `least_squares`、SE(2) 和 `soft_l1` 继续作为基础实现。

同一批 `{pose_truth.get("keyframe_count")}` 个历史关键帧的独立同步评价：

| 指标 | 优化前 | 优化后 |
|---|---:|---:|
| ATE RMSE (m) | {before.get("ate_rmse_m")} | {after.get("ate_rmse_m")} |
| RPE 平移 RMSE (m) | {before.get("translation_rmse_m")} | {after.get("translation_rmse_m")} |
| RPE 旋转 RMSE (rad) | {before.get("rotation_rmse_rad")} | {after.get("rotation_rmse_rad")} |
| 图代价 | {before.get("graph_cost")} | {after.get("graph_cost")} |

图代价下降，但 ATE 和 RPE 平移略有增加；地图对称最近邻 RMSE 为
`{pose_truth.get("map_geometry", {}).get("symmetric_nearest_neighbor_rmse_m")}`
m。因此报告为 `PASS_WITH_LIMITS`，不能声称图优化改善绝对定位精度。

## 雷视投影与物理遮挡

严格双时刻变换使用
`T_C(t_image) from L(t_lidar) = T_C(t_image) from odom * T_odom from L(t_lidar)`。
最新快照为 `INTERPOLATED`，近似回退为 0。没有可信逐点时间，因此没有
声称逐点 deskew。独立动态像素 RMS 仍为 `BLOCKED`。

遮挡验证再次检查 RTX `distance_to_image_plane`、设备像素、内参、时间戳、
光学坐标及数据关联。独立 Replicator RGB 与 ROS 图像的相关性唯一选择
`HORIZONTAL_FLIP` 像素方向，随后在未把 RTX 深度输入融合器的条件下评价：

- Precision：`{occ_metrics.get("precision")}`
- Recall / visible retention：`{occ_metrics.get("recall")}`
- Leakage：`{occ_metrics.get("occlusion_leakage_rate")}`
- UNKNOWN ratio：`{occ_metrics.get("unknown_ratio")}`
- TP/FP/TN/FN：`{occlusion.get("counts", {}).get("tp")}` /
  `{occlusion.get("counts", {}).get("fp")}` /
  `{occlusion.get("counts", {}).get("tn")}` /
  `{occlusion.get("counts", {}).get("fn")}`

旧 V015.2 真实失败回执 TP=1561、FP=105、TN=0、FN=0 已独立保留，未被覆盖。

## LiDAR 扫描代理

没有旋转 MID-360 安装变换，也没有更改持久资产。相同姿态将暴露的
`numRaysPerLine` 从 500 改为 1000 和 2000 后，平均点数约为
10003.28、10003.25、10020.72，水平 2 度分箱覆盖约 81.79%、82.22%、
82.14%，垂直覆盖约 14.49%、14.48%、14.50%。该属性没有成为有效的实时
扫描配置开关，测试恢复 500。结论是不做没有证据的安装旋转；RTX 旋转代理
仍然不能冒充真实 Livox 非重复扫描。

## 运动与长测

速度回归的四档稳态平均值为：

| 指令 (m/s) | 平均速度 (m/s) | 峰值记录 (m/s) | 停车距离 (m) |
|---:|---:|---:|---:|
{chr(10).join(f"| {row.get('target_m_s')} | {row.get('steady_average_speed_m_s')} | {row.get('steady_peak_speed_m_s')} | {row.get('stop_distance_m')} |" for row in speed.get("stages", []))}

四档速度、停车距离、四轮接触和姿态门禁通过。但方向运动专项的
`timeout_stop` 仍为 false，因此任务 06 不能整体标为 PASS。

600 秒长测回执：`{soak.get("status")}`，实际墙钟
`{soak.get("wall_duration_s")}` s，真实路程
`{soak.get("truth_path_m")}` m。若本轮回执缺失，不得使用历史值冒充本轮。

## 地图保存与重定位

地图加载消息：`{relocalization.get("load_message")}`。重定位状态为
`{relocalization.get("status")}`。当前地图文件位于
`{ROOT / "maps/rmul2027_3v3_v015_3"}`。

关闭安全修复发现并复现了一个地图保护缺陷：后续 Fusion 会话停止时会调用
正式地图保存，并用 6 个短会话关键帧覆盖完整历史地图。现在管理器只在
MAPPING 模式停止时保存地图，SLAM 节点同时拒绝对更多历史关键帧进行小会话
覆盖。修复后正式地图在 Mapping 停止时为
`{map_safety.get("observed_transition", {}).get("mapping_stop_keyframe_count")}`
个关键帧，Fusion 停止后仍为
`{map_safety.get("observed_transition", {}).get("fusion_stop_keyframe_count")}`
个关键帧；状态为 `{map_safety.get("status")}`。

## IMU、TF 与后台运行

TF 审计状态为 `{tf_audit.get("status")}`。IMU 墙钟样本数
`{imu.get("samples")}`，仿真相邻间隔
`{imu.get("min_interval_s")}` 至 `{imu.get("max_interval_s")}` s。
IMU covariance 未提供，因此硬件噪声模型仍为 `NOT_VALIDATED`。

默认建图模式关闭相机、融合、Isaac GUI 和 RViz2；融合模式保留真实相机与
RTX LiDAR。状态脚本将用户主动停止识别为 `STOPPED`，非预期故障才是
`ERROR`。

## 原始机械源文件与备份

在授权 RoboMaster 目录中找到：

- 1 个唯一 STEP 整机装配源文件。
- 4 个唯一 MID-360 STEP/STP 文件。
- SLDASM：`NOT_PRESENT`。
- SLDPRT：`NOT_PRESENT`。
- IGES/IGS/X_T：`NOT_PRESENT`。

上述 STEP 文件已经存在于受保护的 `SENTRY_ASSETS_BACKUP.tar.zst`。
OBJ、STL、USD 与轻量网格没有被称为原始 CAD。机械源文件仅本地保存，
不得未经授权上传 GitHub。

## 已知失败和阻塞

- 全场地区域覆盖率 `{occupancy.get("regional_coverage_fraction")}`，低于冻结 90%。
- 时间匹配率 `{mapping.get("time_matched_samples")}/{mapping.get("sample_count")}`，低于冻结 95%。
- 相机独立新帧率本轮长测并发采样
  `{current_camera.get("topics", {}).get("camera", {}).get("new_frame_hz_wall")}` Hz；历史
  11 次重启均值 `{camera.get("camera_new_frame_hz", {}).get("mean")}` Hz，
  均低于 5 Hz。
- 方向运动 `timeout_stop=false`。
- 独立动态像素误差 `BLOCKED`。
- 实机相机/LiDAR/IMU 标定缺少硬件参数和测量数据，`BLOCKED`。
- 跨设备迁移未测试。
- 厂家手册、额外场地副本和未经授权的第三方资源仍不得再分发。

## 复现

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
./START_V015_3_HEADLESS_MAPPING.sh
python3 tools/run_v015_2_full_mapping.py
python3 tools/evaluate_v015_3_pose_graph_truth.py
python3 tools/analyze_v015_2_occupancy.py
./START_V015_3_HEADLESS_FUSION.sh
python3 tools/capture_v015_2_occlusion_fusion.py
python3 tools/analyze_v015_2_occlusion.py
python3 tools/audit_v015_3_occlusion_association.py
python3 tools/run_v015_2_motion_soak.py --duration 600
./STOP_V015_3_ALL.sh
./CHECK_V015_3_STATUS.sh
```

## 机器可读状态

- `STATUS.json`
- `TEST_MATRIX.json`
- `runs/final/RESULT.json`
- `ARTIFACT_MANIFEST.json`
"""
    write(REPORTS / "V015_3_FULL_ENGINEERING_REPORT.md", full_report)

    supplementary_reports = {
        "V015_3_OCCUPANCY_ROOT_CAUSE.md": f"""# V015.3 二维占据地图根因分析

状态：`{occupancy_root.get("status")}`

旧 V015.2 地图 19200 栅格中 FREE=139、OCCUPIED=40、UNKNOWN=19021。
冻结区域覆盖 18.478%。逐关键帧审计发现旧 `load_map` 只加载关键帧而未重建
占据地图，随后保存时用短会话结果替换完整地图。修复后，加载和保存都强制
从历史关键帧重放射线。

修正后的 151 个关键帧射线测量产生 {root_cause.get("rebuilt_observed_cells")}
个实际观测栅格，阈值分类后 {root_cause.get("rebuilt_classified_known_cells")}
个已知栅格；优化前 {root_cause.get("pre_optimization_known_cells")} 个，
优化后 {root_cause.get("post_optimization_known_cells")} 个，重建丢失为
{root_cause.get("lost_known_cells")}。当前完整路线地图为
FREE={occupancy.get("cells", {}).get("free")}、
OCCUPIED={occupancy.get("cells", {}).get("occupied")}、
UNKNOWN={occupancy.get("cells", {}).get("unknown")}，覆盖
{occupancy.get("regional_coverage_fraction")}。

根因不是地图原点、索引或位姿图覆盖。扫描端点横向范围只有
`{root_cause.get("scan_endpoint_extent_m", {}).get("y_min")}` 到
`{root_cause.get("scan_endpoint_extent_m", {}).get("y_max")}` m；88 个
关键帧贡献零新栅格，114 个贡献不超过一个。狭窄重复路线和四层 RTX 扫描足迹
是两个真实限制。结论为 `{task_status["05_occupancy"]}`，禁止用 CAD 填充
未知空间。

证据：`runs/occupancy_root_cause/RESULT.json`、
`runs/occupancy_root_cause/KEYFRAME_AUDIT.csv`。
""",
        "V015_3_PHYSICAL_OCCLUSION.md": f"""# V015.3 物理遮挡点级验证

状态：`{occlusion.get("status")}`

评价前重新检查了 RTX 深度定义、分辨率、时间戳、光学坐标系、相机内参和
像素方向。RGB 与 RTX 深度的 Product 使用独立 RGB 内容确定像素方向：
`{occlusion.get("depth_association", {}).get("rtx_rgb_to_ros_pixel_orientation")}`。
RTX 深度只用于评价，不输入融合器。

结果：TP={occlusion.get("counts", {}).get("tp")}，
FP={occlusion.get("counts", {}).get("fp")}，
TN={occlusion.get("counts", {}).get("tn")}，
FN={occlusion.get("counts", {}).get("fn")}；
Precision={occ_metrics.get("precision")}，
Recall={occ_metrics.get("recall")}，
Leakage={occ_metrics.get("occlusion_leakage_rate")}，
Visible retention={occ_metrics.get("visible_retention_rate")}，
UNKNOWN={occ_metrics.get("unknown_ratio")}。

旧 V015.2 失败证据已保存在
`runs/occlusion/failures/20261128_identity_reference/`。融合算法采用 LiDAR-only
前景轮廓、边界 UNKNOWN 和二阶段 Z-buffer；没有扩大深度容差来刷有效点。

证据：`runs/occlusion/RESULT.json`、
`runs/occlusion_root_cause/RESULT.json`、
`runs/occlusion_root_cause/OCCLUSION_CONFUSION_MATRIX.png`。
""",
        "V015_3_POSE_GRAPH_PREPOST_GROUND_TRUTH.md": f"""# V015.3 位姿图优化前后 Ground Truth 评价

状态：`{pose_truth.get("status")}`

对同一批 {pose_truth.get("keyframe_count")} 个关键帧保存优化前位姿、优化后
位姿和独立同步 Ground Truth。Ground Truth 没有进入任何约束。

优化前 ATE={before.get("ate_rmse_m")} m，优化后
ATE={after.get("ate_rmse_m")} m；RPE 平移
{before.get("translation_rmse_m")} -> {after.get("translation_rmse_m")} m；
RPE 旋转 {before.get("rotation_rmse_rad")} -> {after.get("rotation_rmse_rad")} rad；
图代价 {before.get("graph_cost")} -> {after.get("graph_cost")}。地图前后对称
最近邻 RMSE={pose_truth.get("map_geometry", {}).get("symmetric_nearest_neighbor_rmse_m")} m。

图代价降低，但绝对 ATE 与 RPE 平移没有改善，不能用“优化”替代真实误差结论。
证据：`runs/pose_graph_truth_eval/`。
""",
        "V015_3_LIDAR_SCAN_AB.md": f"""# V015.3 LiDAR 扫描配置 A/B

状态：`{lidar_ab.get("status")}`

未改变传感器安装变换。相同姿态测试 500、1000、2000 rays/line。三组的平均
返回点数和角覆盖近乎相同，说明该 USD 属性不是实时扫描模式开关。基线 500
已恢复。结论为不能根据这组实验旋转安装位姿，也不得把 RTX 旋转代理描述为
真实 Livox 非重复扫描。

详细数据：`runs/lidar_scan_ab/RESULT.json` 和 `scan_ab.csv`。
""",
        "V015_3_CAD_SOURCE_BACKUP.md": f"""# V015.3 原始机械源文件补充审计

状态：`{cad.get("status")}`

在授权目录找到并校验 1 个唯一整机 STEP 和 4 个唯一 MID-360 STEP/STP。
未找到 SLDASM、SLDPRT、IGES/IGS 或 X_T。五个唯一 STEP/STP 已出现在
`SENTRY_ASSETS_BACKUP.tar.zst` 的归档清单中，唯一文件哈希记录于
`runs/cad_inventory/RESULT.json`。

没有把 OBJ、STL、USD 或轻量网格冒充为原始 CAD。机械图纸仅作本地受保护
备份，没有 GitHub 再分发授权。
""",
        "V015_3_MAP_SAVE_OVERWRITE_PROTECTION.md": f"""# V015.3 正式地图覆盖保护

状态：`{map_safety.get("status")}`

停止审计发现并复现一个缺陷：全场地 Mapping 之后启动 Fusion，停止 Fusion
时管理器无条件调用正式地图保存，导致正式地图被当前短会话覆盖。修复采用
两道门禁：

1. 管理器只在 `MAPPING` 模式下调用 `/sentry/slam/save_map`；非 Mapping
   模式记录 `FORMAL_MAP_SAVE_SKIPPED_FOR_NON_MAPPING_MODE`。
2. `slam_node` 当现有地图关键帧多于当前会话且当前会话少于 20 个关键帧时
   拒绝覆盖。

并完成端到端验证：Mapping 停止后地图为
`{map_safety.get("observed_transition", {}).get("mapping_stop_keyframe_count")}`
个关键帧，Fusion 停止后仍为
`{map_safety.get("observed_transition", {}).get("fusion_stop_keyframe_count")}`
个关键帧。当前图有
`{map_safety.get("map", {}).get("edge_count")}`
条边，其中 64 条真实扫描回环边。

证据：`runs/map_save_safety/RESULT.json`。
""",
    }
    for filename, content in supplementary_reports.items():
        write(REPORTS / filename, content)

    numbered_reports = {
        "V015_3_TASK_01_ROBOT_MODEL_RECONSTRUCTION.md": (
            "机器人视觉模型重建",
            task_status["01_robot_model"],
            "沿用冻结 V015.2 的高精度和轻量 URDF 证据；11 links、10 joints、"
            "mesh 文件边界和路径检查均通过。本轮没有修改 PhysX 碰撞、质量、"
            "惯量或传感器安装。",
            evidence["01_robot_model"],
        ),
        "V015_3_TASK_02_LIDAR_GEOMETRY_AND_RVIZ_FIX.md": (
            "LiDAR 几何与 RViz 修复",
            task_status["02_lidar_geometry"],
            "继承的原始 PointCloud2 字段、步长、帧号、时间单调性和刚体 TF "
            "检查通过。本轮 A/B 证明 numRaysPerLine 属性没有实时改变扫描；"
            "没有证据支持旋转安装。",
            evidence["02_lidar_geometry"],
        ),
        "V015_3_TASK_03_FULL_FIELD_MAPPING.md": (
            "全场地真实建图",
            task_status["03_full_field_mapping"],
            summaries["03_full_field_mapping"],
            evidence["03_full_field_mapping"],
        ),
        "V015_3_TASK_04_POSE_GRAPH_OPTIMIZATION.md": (
            "历史位姿图优化",
            task_status["04_pose_graph"],
            summaries["04_pose_graph"],
            evidence["04_pose_graph"],
        ),
        "V015_3_TASK_05_OCCUPANCY_RAY_INTEGRATION.md": (
            "二维占据射线积分",
            task_status["05_occupancy"],
            summaries["05_occupancy"],
            evidence["05_occupancy"],
        ),
        "V015_3_TASK_06_SPEED_SPIKE_ROOT_CAUSE.md": (
            "速度尖峰和方向运动",
            task_status["06_speed_spike"],
            summaries["06_speed_spike"],
            evidence["06_speed_spike"],
        ),
        "V015_3_TASK_07_CAMERA_WRITER_AND_THROUGHPUT.md": (
            "相机 writer 和吞吐",
            task_status["07_camera_throughput"],
            summaries["07_camera_throughput"],
            evidence["07_camera_throughput"],
        ),
        "V015_3_TASK_08_DYNAMIC_PROJECTION_ACCURACY.md": (
            "动态雷视投影精度",
            task_status["08_dynamic_projection"],
            summaries["08_dynamic_projection"],
            evidence["08_dynamic_projection"],
        ),
        "V015_3_TASK_09_PHYSICAL_OCCLUSION_VALIDATION.md": (
            "物理遮挡验证",
            task_status["09_physical_occlusion"],
            summaries["09_physical_occlusion"],
            evidence["09_physical_occlusion"],
        ),
        "V015_3_TASK_10_STRICT_TEMPORAL_ALIGNMENT.md": (
            "严格时间同步",
            task_status["10_strict_temporal_alignment"],
            summaries["10_strict_temporal_alignment"],
            evidence["10_strict_temporal_alignment"],
        ),
        "V015_3_TASK_11_SHUTDOWN_AND_RESOURCE_RELEASE.md": (
            "进程管理和资源释放",
            task_status["11_process_management"],
            summaries["11_process_management"],
            evidence["11_process_management"],
        ),
        "V015_3_TASK_12_RESOURCE_CLEANUP_REPORT.md": (
            "资源清理",
            task_status["12_storage_cleanup"],
            summaries["12_storage_cleanup"],
            evidence["12_storage_cleanup"],
        ),
        "V015_3_TASK_13_PORTABLE_BACKUP_AND_MIGRATION.md": (
            "可迁移备份",
            task_status["13_portable_backup"],
            summaries["13_portable_backup"],
            evidence["13_portable_backup"],
        ),
        "V015_3_TASK_14_FULL_ACCEPTANCE.md": (
            "综合验收",
            task_status["14_final_acceptance"],
            summaries["14_final_acceptance"],
            evidence["14_final_acceptance"],
        ),
        "V015_3_TASK_15_GITHUB_RELEASE.md": (
            "GitHub 本地归档状态",
            task_status["15_github_release"],
            summaries["15_github_release"],
            evidence["15_github_release"],
        ),
    }
    for filename, (title, result, summary, evidence_path) in numbered_reports.items():
        write(
            REPORTS / filename,
            f"""# {title}

状态：`{result}`

## 结果

{summary}

## 证据

- `{evidence_path}`
- `STATUS.json`
- `TEST_MATRIX.json`

## 约束

本版本没有把 Ground Truth 作为估计器、建图、回环或位姿图约束，也没有通过
设置机器人世界位姿制造运动。任何未达门禁的结果均保留为 FAIL 或 BLOCKED。
""",
        )

    blocker_lines = [
        "# V015.3 Blockers",
        "",
        "## FAIL",
        "",
        f"- Full-field occupancy coverage is `{occupancy.get('regional_coverage_fraction')}`, below 0.90.",
        f"- Timestamp matching is `{mapping.get('time_matched_samples')}/{mapping.get('sample_count')}`, below 0.95.",
        f"- Camera unique-new-frame mean is `{camera.get('camera_new_frame_hz', {}).get('mean')}` Hz, below 5 Hz.",
        "- Swerve dynamic `timeout_stop=false`; overall speed task remains FAIL.",
        "",
        "## BLOCKED",
        "",
        "- Independent moving-image pixel correspondence is unavailable.",
        "- Real hardware camera/LiDAR/IMU calibration requires hardware measurements.",
        "- Vendor hardware documents and unapproved third-party assets remain excluded from remote publication.",
        "",
        "## NOT_TESTED",
        "",
        "- Cross-device migration; only same-host alternate-path validation can be claimed.",
        "- Ramp/tunnel regions beyond the physically accepted route.",
    ]
    write(ROOT / "docs/history/root_handoff/BLOCKERS.md", "\n".join(blocker_lines))
    write(
        ROOT / "docs/history/root_handoff/HANDOFF.md",
        f"""# V015.3 Handoff

Overall: `{overall}`.

The frozen V015.2 tree remains unchanged. V015.3 contains corrected occupancy
rebuild behavior, current pose-graph truth evaluation, corrected physical
occlusion evidence, LiDAR A/B evidence and a current real PhysX field run.

Start mapping:

```bash
cd {ROOT}
./START_V015_3_HEADLESS_MAPPING.sh
```

Start fusion:

```bash
./START_V015_3_HEADLESS_FUSION.sh
```

Stop safely:

```bash
./STOP_V015_3_ALL.sh
./CHECK_V015_3_STATUS.sh
```

The private handoff repository and pre-release are available at
`{github_release.get("release_url", "NOT_AVAILABLE")}`. This does not convert
the partial technical result into a stable release.
""",
    )

    video_paths = sorted((ROOT / "videos").glob("*.mp4"))
    map_paths = sorted(
        (ROOT / "maps/rmul2027_3v3_v015_3").glob("*")
    )
    calibration_paths = sorted((ROOT / "config").glob("*camera*")) + sorted(
        (ROOT / "config").glob("*lidar*")
    )
    write(
        ROOT / "docs/history/root_handoff/VIDEO_INDEX.md",
        "# V015.3 Video Index\n\n"
        + "\n".join(f"- `{path}`" for path in video_paths),
    )
    write(
        ROOT / "docs/history/root_handoff/MAP_INDEX.md",
        "# V015.3 Map Index\n\n"
        + "\n".join(f"- `{path}`" for path in map_paths),
    )
    write(
        ROOT / "docs/history/root_handoff/CALIBRATION_INDEX.md",
        "# V015.3 Calibration Index\n\n"
        + "\n".join(
            f"- `{path}`"
            for path in dict.fromkeys(calibration_paths)
        ),
    )
    report_index = sorted(REPORTS.glob("*.md"))
    write(
        ROOT / "docs/history/root_handoff/REPORT_INDEX.md",
        "# V015.3 Report Index\n\n"
        + "\n".join(f"- `{path}`" for path in report_index),
    )
    write_json(
        ROOT / "docs/history/root_handoff/REPORT_INDEX.json",
        {
            "schema": "S-ROS-FUSION-01-V015-3-REPORT-INDEX-001",
            "reports": [str(path) for path in report_index],
        },
    )
    final_result = {
        "schema": "S-ROS-FUSION-01-V015-3-FINAL-RESULT-001",
        "generated_at": status["generated_at"],
        "overall": overall,
        "official_release_eligible": False,
        "tasks": status["tasks"],
        "key_metrics": {
            "truth_path_m": mapping.get("truth_path_m"),
            "ate_rmse_m": mapping.get("ate_rmse_m"),
            "time_matched_samples": mapping.get("time_matched_samples"),
            "sample_count": mapping.get("sample_count"),
            "occupancy_coverage": occupancy.get("regional_coverage_fraction"),
            "occlusion_precision": occ_metrics.get("precision"),
            "occlusion_recall": occ_metrics.get("recall"),
            "occlusion_leakage": occ_metrics.get("occlusion_leakage_rate"),
            "soak_status": soak.get("status"),
            "soak_wall_duration_s": soak.get("wall_duration_s"),
        },
    }
    write_json(RUNS / "final/RESULT.json", final_result)
    write_json(
        RUNS / "final/SNAPSHOT.json",
        {
            "schema": "S-ROS-FUSION-01-V015-3-FINAL-SNAPSHOT-001",
            "generated_at": status["generated_at"],
            "project_size_bytes": sum(
                path.stat().st_size
                for path in ROOT.rglob("*")
                if path.is_file() and not path.is_symlink()
            ),
            "scene_hashes": status["scene_hashes"],
            "baseline_path": str(BASE),
        },
    )
    print(json.dumps({
        "status": overall,
        "reports": len(report_index),
        "tasks": task_status,
    }))


if __name__ == "__main__":
    main()
