#!/usr/bin/env python3
"""Build evidence-backed repository memory and recovery manifests."""

from __future__ import annotations

import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT.parent
BACKUPS = Path("/home/xkddyl/RoboMaster/Engineering_Backups")
FIELD = Path(
    "/home/xkddyl/RmNature/project/RMUL2027_IsaacSim_PreRL_Starter/"
    "RMUL2027_IsaacSim_PreRL"
)
OPENCALIB = Path("/home/xkddyl/RoboMaster/OpenCalib_Isaac")
ISAAC_ROOT = Path(
    "/home/xkddyl/RoboMaster/toolchains/isaac601_lab_beta2p1"
)
ROBOT_ASSET_REMOTE = "https://github.com/xkddyl/sentry-simulation-assets.git"
FIELD_RELEASE = (
    "https://github.com/hxyulin/rm-map-tools/releases/download/"
    "rm2027-assets-20261015/rm2027-simulators.zip"
)
FIELD_SUMS = (
    "https://github.com/hxyulin/rm-map-tools/releases/download/"
    "rm2027-assets-20261015/SHA256SUMS.txt"
)


def load(path: Path, default=None):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {} if default is None else default


def sha256(path: Path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def write(path: Path, text: str):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text.rstrip() + "\n", encoding="utf-8")


def write_json(path: Path, value):
    write(path, json.dumps(value, indent=2, ensure_ascii=False))


def file_size(path: Path):
    if not path.exists():
        return 0
    if path.is_file():
        return path.stat().st_size
    return sum(
        item.stat().st_size
        for item in path.rglob("*")
        if item.is_file() and not item.is_symlink()
    )


def git_output(*args, cwd=ROOT):
    result = subprocess.run(
        ["git", *args],
        cwd=cwd,
        text=True,
        capture_output=True,
        check=False,
    )
    return result.stdout.strip() if result.returncode == 0 else None


def version_rows():
    definitions = [
        ("V013", "S-ROS-FUSION-01", "scenes/Sentry_S_ROS_FUSION_01_SENSORS_v013.usda"),
        ("V014", "S-ROS-FUSION-01-V014", "scenes/Sentry_S_ROS_FUSION_01_SENSORS_v014.usda"),
        ("V014.1", "S-ROS-FUSION-01-V014-1", "scenes/Sentry_V014_1_RMUL2027_3V3.usda"),
        ("V014.2", "S-ROS-FUSION-01-V014-2", "scenes/Sentry_V014_2_RMUL2027_3V3.usda"),
        ("V014-3V3", "S-ROS-FUSION-01-V014-3V3", "scenes/Sentry_V014_RMUL2027_3V3.usda"),
        ("V015", "S-ROS-FUSION-01-V015", "scenes/Sentry_V015_RMUL2027_3V3.usda"),
        ("V015.1", "S-ROS-FUSION-01-V015-1", "scenes/Sentry_V015_1_RMUL2027_3V3.usda"),
        ("V015.2", "S-ROS-FUSION-01-V015-2", "scenes/Sentry_V015_2_RMUL2027_3V3.usda"),
        ("V015.3", "S-ROS-FUSION-01-V015-3", "scenes/Sentry_V015_3_RMUL2027_3V3.usda"),
    ]
    rows = []
    for label, directory, scene_relative in definitions:
        path = GENERATED / directory
        scene = path / scene_relative
        status = load(path / "STATUS.json")
        rows.append(
            {
                "version": label,
                "directory": str(path),
                "size_bytes": file_size(path),
                "git_commit": git_output("rev-parse", "HEAD", cwd=path),
                "git_branch": git_output(
                    "rev-parse", "--abbrev-ref", "HEAD", cwd=path
                ),
                "status": (
                    status.get("overall_status")
                    or status.get("overall")
                    or "NOT_PRESENT"
                ),
                "scene": str(scene) if scene.is_file() else None,
                "scene_sha256": sha256(scene) if scene.is_file() else None,
                "report_count": (
                    len(list((path / "reports").glob("*.md")))
                    if (path / "reports").is_dir()
                    else 0
                ),
                "archive_relative_path": f"versions/{directory}",
                "restore_entry": (
                    "SENTRY_HISTORY_V013_V015_3.tar.zst::"
                    f"versions/{directory}; V015.2/V015.3 also include "
                    "Git bundles when present"
                ),
            }
        )
    return rows


def usd_dependencies():
    starts = [
        ROOT / "scenes/Sentry_V015_3_RMUL2027_3V3.usda",
        ROOT / "scenes/Sentry_V015_3_MAPPING_RMUL2027_3V3.usda",
        ROOT / "scenes/Sentry_V014_2_OpenCalib.usda",
    ]
    visited = set()
    queue = list(starts)
    unresolved = []
    pattern = re.compile(r"@([^@\n]+)@")
    extensions = {".usd", ".usda", ".usdc"}
    while queue:
        source = queue.pop(0)
        source = source.resolve()
        if source in visited:
            continue
        visited.add(source)
        if not source.is_file():
            unresolved.append({"source": None, "reference": str(source)})
            continue
        text = source.read_text(encoding="utf-8", errors="ignore")
        for reference in pattern.findall(text):
            if not any(reference.lower().endswith(ext) for ext in extensions):
                continue
            target = Path(reference)
            if not target.is_absolute():
                target = source.parent / target
            target = target.resolve()
            if target.is_file() and target.suffix.lower() in extensions:
                queue.append(target)
            elif reference.startswith("/"):
                unresolved.append(
                    {"source": str(source), "reference": reference}
                )
    return {
        "resolved_files": [
            {
                "path": str(path),
                "sha256": sha256(path),
                "size_bytes": path.stat().st_size,
            }
            for path in sorted(visited)
            if path.is_file()
        ],
        "unresolved": unresolved,
    }


def secret_scan():
    tracked = [path for path in git_output("ls-files").splitlines() if path]
    patterns = {
        "github_token": re.compile(rb"gh[pousr]_[A-Za-z0-9]{20,}"),
        "openai_or_deepseek_key": re.compile(rb"sk-[A-Za-z0-9_-]{20,}"),
        "aws_access_key": re.compile(rb"AKIA[0-9A-Z]{16}"),
        "private_key": re.compile(
            rb"-----BEGIN (RSA |EC |OPENSSH )?PRIVATE KEY-----"
        ),
        "credential_assignment": re.compile(
            rb"(?i)(password|passwd|secret|api[_-]?key)\s*[:=]\s*[^\s#]{8,}"
        ),
    }
    hits = []
    for relative in tracked:
        path = ROOT / relative
        if not path.is_file() or path.is_symlink():
            continue
        try:
            data = path.read_bytes()
        except OSError:
            continue
        for finding, pattern in patterns.items():
            for match in pattern.finditer(data):
                hits.append(
                    {
                        "type": finding,
                        "path": relative,
                        "line": data.count(b"\n", 0, match.start()) + 1,
                    }
                )
    history_output = git_output(
        "log",
        "--all",
        "--format=%H",
    ) or ""
    history_commits = [row for row in history_output.splitlines() if row]
    history_hits = []
    for commit in history_commits:
        result = subprocess.run(
            [
                "git",
                "grep",
                "-I",
                "-n",
                "-E",
                "gh[pousr]_[A-Za-z0-9]{20,}|"
                "sk-[A-Za-z0-9_-]{20,}|"
                "AKIA[0-9A-Z]{16}|"
                "-----BEGIN (RSA |EC |OPENSSH )?PRIVATE KEY-----",
                commit,
                "--",
            ],
            cwd=ROOT,
            text=True,
            capture_output=True,
            check=False,
        )
        if result.stdout:
            history_hits.append(
                {"commit": commit, "matches": result.stdout.splitlines()}
            )
    return {
        "schema": "S-ROS-FUSION-01-V015-3-SECRET-SCAN-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": "PASS" if not hits and not history_hits else "FAIL",
        "tracked_files_scanned": len(tracked),
        "history_commits_scanned": len(history_commits),
        "current_tree_hits": hits,
        "history_hits": history_hits,
        "scope": (
            "High-confidence token/key/private-key signatures. This scan does "
            "not prove the absence of every possible secret."
        ),
    }


def task_queue(status):
    return {
        "schema": "TAIHE-SENTRY-TASK-QUEUE-001",
        "version": "V015.3",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "priority_order": [
            "P0-01",
            "P0-02",
            "P0-03",
            "P0-04",
            "P0-08",
            "P1-05",
            "P1-06",
            "P1-07",
            "P2-09",
            "P2-10",
            "P2-11",
            "P2-12",
            "P2-13",
            "P2-14",
        ],
        "tasks": [
            {
                "id": "P0-01",
                "title": "底盘超时停车机制修复",
                "priority": "P0",
                "status": "FAIL",
                "background": "Swerve dynamic test reports timeout_stop=false.",
                "depends_on": [],
                "source": ["tools/v014_motion_runtime.py", "tools/run_v014_1_swerve_dynamic_test.py"],
                "reports": ["reports/V015_3_TASK_06_SPEED_SPIKE_ROOT_CAUSE.md"],
                "evidence": ["runs/v014_1_dynamic/RESULT.json"],
                "acceptance": "Timeout produces zero wheel targets and verified stop.",
                "reproduce": "python3 tools/run_v014_1_swerve_dynamic_test.py",
                "deliverables": ["code fix", "focused regression", "Chinese report"],
                "blocker": None,
                "completion": "All swerve dynamic checks true and repeated three times.",
            },
            {
                "id": "P0-02",
                "title": "SLAM处理积压与实时性优化",
                "priority": "P0",
                "status": "FAIL",
                "background": "Timestamp matching and processing lag remain below frozen route gates.",
                "depends_on": [],
                "source": ["ros2_ws/src/sentry_slam", "ros2_ws/src/sentry_fusion"],
                "reports": ["reports/V015_3_TASK_03_FULL_FIELD_MAPPING.md"],
                "evidence": ["runs/full_field_mapping/RESULT.json"],
                "acceptance": "At least 95% synchronized route samples; bounded queues.",
                "reproduce": "./START_V015_3_HEADLESS_MAPPING.sh && python3 tools/run_v015_2_full_mapping.py",
                "deliverables": ["latency profile", "queue fix", "full regression"],
                "blocker": None,
                "completion": "Frozen time-match gate passes without reducing route.",
            },
            {
                "id": "P0-03",
                "title": "概率占据地图覆盖率及正确性",
                "priority": "P0",
                "status": "FAIL",
                "background": "Known-cell coverage is 22.17%, below 90%.",
                "depends_on": ["P0-02"],
                "source": ["ros2_ws/src/sentry_slam/sentry_slam/slam_node.py"],
                "reports": ["reports/V015_3_OCCUPANCY_ROOT_CAUSE.md"],
                "evidence": ["runs/occupancy_mapping/RESULT.json"],
                "acceptance": "Frozen region coverage >= 0.90 with FREE/OCCUPIED/UNKNOWN.",
                "reproduce": "python3 tools/analyze_v015_2_occupancy.py",
                "deliverables": ["sensor/route improvement", "map", "independent geometry check"],
                "blocker": None,
                "completion": "Coverage and correctness gates pass using real observations.",
            },
            {
                "id": "P0-04",
                "title": "轨迹评价及位姿图优化验证",
                "priority": "P0",
                "status": "PASS_WITH_LIMITS",
                "background": "Pre/post metrics exist; optimization does not materially improve absolute ATE.",
                "depends_on": ["P0-02"],
                "source": ["ros2_ws/src/sentry_slam/sentry_slam/slam_node.py", "tools/evaluate_v015_3_pose_graph_truth.py"],
                "reports": ["reports/V015_3_POSE_GRAPH_PREPOST_GROUND_TRUTH.md"],
                "evidence": ["runs/pose_graph_truth_eval/RESULT.json"],
                "acceptance": "Historical optimization improves graph without degrading evaluated ATE.",
                "reproduce": "python3 tools/evaluate_v015_3_pose_graph_truth.py",
                "deliverables": ["algorithm review", "robustness and covariance study"],
                "blocker": "Current graph change is technically valid but only marginal.",
                "completion": "Repeatable accuracy improvement and robust loop rejection.",
            },
            {
                "id": "P1-05",
                "title": "相机writer与真实图像吞吐优化",
                "priority": "P1",
                "status": "FAIL",
                "background": "Wall-clock unique-new-frame throughput remains below 5 Hz.",
                "depends_on": [],
                "source": ["config/S_ROS_FUSION_01_V014_2.json", "tools/run_v015_2_camera_throughput.py"],
                "reports": ["reports/V015_3_TASK_07_CAMERA_WRITER_AND_THROUGHPUT.md"],
                "evidence": ["runs/camera_performance/v015_3_during_soak.json"],
                "acceptance": "Three cold starts and restarts sustain >=5 Hz real new frames.",
                "reproduce": "python3 tools/run_v015_2_camera_throughput.py --duration 30 --label review",
                "deliverables": ["profiling", "writer fix", "three cold starts"],
                "blocker": None,
                "completion": "5 Hz gate passes without reusing frames.",
            },
            {
                "id": "P1-06",
                "title": "独立遮挡样本复测",
                "priority": "P1",
                "status": "PASS",
                "background": "Corrected pixel orientation and LiDAR-only silhouette classifier pass frozen metrics.",
                "depends_on": [],
                "source": ["ros2_ws/src/sentry_fusion/sentry_fusion/fusion_node.py", "tools/analyze_v015_2_occlusion.py"],
                "reports": ["reports/V015_3_PHYSICAL_OCCLUSION.md"],
                "evidence": ["runs/occlusion/RESULT.json"],
                "acceptance": "Precision >=0.95, recall >=0.80, leakage <=0.05.",
                "reproduce": "python3 tools/analyze_v015_2_occlusion.py",
                "deliverables": ["additional layouts", "robustness regression"],
                "blocker": None,
                "completion": "Repeated across distances/layouts without threshold relaxation.",
            },
            {
                "id": "P1-07",
                "title": "动态雷视投影独立评价",
                "priority": "P1",
                "status": "BLOCKED",
                "background": "No independent moving-image correspondence.",
                "depends_on": ["P1-05"],
                "source": ["tools/run_v014_2_dynamic_fusion_test.py", "ros2_ws/src/sentry_fusion"],
                "reports": ["reports/V015_2_DYNAMIC_PROJECTION_ACCURACY.md"],
                "evidence": ["../S-ROS-FUSION-01-V015-2/runs/dynamic_projection_accuracy/RESULT.json"],
                "acceptance": "Independent RMS/P95/max for static and dynamic cases.",
                "reproduce": "See report; independent correspondence must be captured first.",
                "deliverables": ["independent truth", "strict synchronization", "report"],
                "blocker": "No trustworthy independent pixel correspondence.",
                "completion": "Independent truth and all motion states pass.",
            },
            {
                "id": "P0-08",
                "title": "正式地图保护及综合回归",
                "priority": "P0",
                "status": "PASS",
                "background": "Formal map overwrite was reproduced and fixed.",
                "depends_on": [],
                "source": ["tools/v015_3_manager.sh", "ros2_ws/src/sentry_slam/sentry_slam/slam_node.py"],
                "reports": ["reports/V015_3_MAP_SAVE_OVERWRITE_PROTECTION.md"],
                "evidence": ["runs/map_save_safety/RESULT.json"],
                "acceptance": "Fusion stop never overwrites larger formal keyframe history.",
                "reproduce": "python3 tools/audit_v015_3_map_save_safety.py",
                "deliverables": ["ongoing regression in full acceptance"],
                "blocker": None,
                "completion": "Regression remains green after later map changes.",
            },
            {
                "id": "P2-09",
                "title": "真正多区域建图",
                "priority": "P2",
                "status": "NOT_TESTED",
                "depends_on": ["P0-02", "P0-03"],
                "source": ["tools/run_v015_2_full_mapping.py"],
                "reports": ["reports/V015_3_TASK_03_FULL_FIELD_MAPPING.md"],
                "evidence": ["runs/full_field_mapping/RESULT.json"],
                "acceptance": "Cover multiple independently observable field regions.",
                "reproduce": "Design and validate a new physically safe route first.",
                "deliverables": ["route safety case", "full map", "coverage report"],
                "blocker": "Only narrow corridor proven physically safe.",
                "completion": "Multi-region truth and coverage gates pass.",
            },
            {
                "id": "P2-10",
                "title": "RViz完整机械模型动态验收",
                "priority": "P2",
                "status": "PASS_WITH_LIMITS",
                "depends_on": [],
                "source": ["models/Sentry_V015_2_RobotModel_high.urdf", "models/Sentry_V015_2_RobotModel_light.urdf"],
                "reports": ["reports/V015_3_TASK_01_ROBOT_MODEL_RECONSTRUCTION.md"],
                "evidence": ["../S-ROS-FUSION-01-V015-2/runs/robot_model/MODEL_VERIFY.json"],
                "acceptance": "All links/joints match live PhysX across full motion.",
                "reproduce": "Run GUI inspection and joint sweep matrix.",
                "deliverables": ["dynamic all-link visual comparison"],
                "blocker": None,
                "completion": "Per-link geometry and dynamic joints independently pass.",
            },
            {
                "id": "P2-11",
                "title": "Headless启动根因调查",
                "priority": "P2",
                "status": "PASS_WITH_LIMITS",
                "depends_on": [],
                "source": ["tools/launch_headless.sh", "tools/open_v015_2_headless_scene.py"],
                "reports": ["reports/V015_1_HEADLESS_RUNTIME.md"],
                "evidence": ["runs/portable_migration/RESULT.json"],
                "acceptance": "Repeated headless cold start and mode switch without duplicate processes.",
                "reproduce": "Run backup verifier and mode-switch regression.",
                "deliverables": ["stress matrix over repeated starts"],
                "blocker": None,
                "completion": "Repeated starts remain within resource budget.",
            },
            {
                "id": "P2-12",
                "title": "跨设备运行验证",
                "priority": "P2",
                "status": "NOT_TESTED",
                "depends_on": [],
                "source": ["BOOTSTRAP.sh"],
                "reports": ["reports/V015_3_GITHUB_DISASTER_RECOVERY_REPORT.md"],
                "evidence": ["REMOTE_RECOVERY_RESULT.json"],
                "acceptance": "Second physical computer restores and runs.",
                "reproduce": "Follow RECOVERY_GUIDE on another host.",
                "deliverables": ["cross-device result"],
                "blocker": "No second physical computer available.",
                "completion": "Cross-device clone, download and smoke test pass.",
            },
            {
                "id": "P2-13",
                "title": "真实硬件参数收集",
                "priority": "P2",
                "status": "BLOCKED",
                "depends_on": [],
                "source": ["config/SENSOR_HARDWARE_PARAMETERS.json"],
                "reports": ["reports/SENSOR_HARDWARE_AND_SIM_AUDIT.md"],
                "evidence": ["STATUS.json"],
                "acceptance": "Exact camera/lens model and measured calibration provided.",
                "reproduce": "Hardware owner supplies serial/model and calibration data.",
                "deliverables": ["hardware calibration package"],
                "blocker": "Physical measurements unavailable.",
                "completion": "Measured K/D/extrinsics imported and validated.",
            },
            {
                "id": "P2-14",
                "title": "原始SolidWorks图纸缺项",
                "priority": "P2",
                "status": "BLOCKED",
                "depends_on": [],
                "source": ["runs/cad_inventory/RESULT.json"],
                "reports": ["reports/V015_3_CAD_SOURCE_BACKUP.md"],
                "evidence": ["runs/cad_inventory/RESULT.json"],
                "acceptance": "Authorized SLDASM/SLDPRT source exists and is protected.",
                "reproduce": "Search authorized team storage when files are supplied.",
                "deliverables": ["source CAD backup"],
                "blocker": "SLDASM/SLDPRT are NOT_PRESENT.",
                "completion": "Authorized native source CAD is archived remotely.",
            },
        ],
    }


def main():
    status = load(ROOT / "docs/history/root_handoff/STATUS.json")
    final = load(ROOT / "runs/final/RESULT.json")
    cad = load(ROOT / "runs/cad_inventory/RESULT.json")
    backup_manifest = load(BACKUPS / "BACKUP_MANIFEST.json")
    remote_packages = load(ROOT / "REMOTE_ASSET_PACKAGES.json")
    versions = version_rows()
    graph = usd_dependencies()
    scan = secret_scan()
    queue = task_queue(status)
    tracked_files = set((git_output("ls-files") or "").splitlines())
    commit = git_output("rev-parse", "HEAD")
    remote = git_output("remote", "get-url", "origin")
    now = datetime.now(timezone.utc).isoformat()
    required_paths = [
        ROOT / "README.md",
        ROOT / "AGENTS.md",
        ROOT / "docs/history/root_handoff/STATUS.json",
        ROOT / "docs/history/root_handoff/TEST_MATRIX.json",
        ROOT / "docs/history/root_handoff/BLOCKERS.md",
        ROOT / "docs/history/root_handoff/HANDOFF.md",
        ROOT / "reports/V015_3_FULL_ENGINEERING_REPORT.md",
        ROOT / "reports/V015_3_FULL_ENGINEERING_REPORT.pdf",
        ROOT / "maps/rmul2027_3v3_v015_3/keyframes/keyframes.json",
        ROOT / "maps/rmul2027_3v3_v015_3/pose_graph.json",
    ]
    path_rows = [
        {
            "path": str(path),
            "exists": path.exists(),
            "size_bytes": path.stat().st_size if path.is_file() else None,
            "sha256": sha256(path) if path.is_file() else None,
            "recovery": (
                "Git tree"
                if path.is_relative_to(ROOT)
                and str(path.relative_to(ROOT)) in tracked_files
                else "Release acceptance archive"
                if path.is_relative_to(ROOT)
                else "External remote source"
            ),
        }
        for path in required_paths
    ]
    write_json(
        ROOT / "PROJECT_PATH_MANIFEST.json",
        {
            "schema": "TAIHE-SENTRY-PATH-MANIFEST-001",
            "project_root": str(ROOT),
            "portable_root": ".",
            "asset_root_variable": "${SENTRY_ASSET_ROOT}",
            "environment_variables": {
                "SENTRY_PROJECT_ROOT": "portable project root",
                "SENTRY_ASSET_ROOT": "downloaded asset root",
                "ISAAC_SIM_ROOT": "Isaac Sim installation root",
                "ROS_DOMAIN_ID": "default 57",
                "RMW_IMPLEMENTATION": "default rmw_fastrtps_cpp",
            },
            "mappings": {
                "robot_upstream": {
                    "old_prefix": (
                        "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/"
                        "Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/"
                        "generated/"
                    ),
                    "new": "${SENTRY_ASSET_ROOT}/upstream/",
                    "source": "SENTRY_V015_3_ROBOT_RUNTIME_ASSETS Release archive",
                },
                "field": {
                    "old_prefix": str(FIELD),
                    "new": "${SENTRY_ASSET_ROOT}/field/",
                    "source": FIELD_RELEASE,
                },
                "opencalib": {
                    "old_prefix": str(OPENCALIB),
                    "new": "${SENTRY_ASSET_ROOT}/opencalib/",
                    "source": "SENTRY_OPENCALIB_COMPAT Release archive",
                },
                "isaac_toolchain": {
                    "old_prefix": str(ISAAC_ROOT),
                    "new": "${ISAAC_SIM_ROOT}",
                    "source": "operator-provided compatible Isaac Sim installation",
                },
            },
            "required_files": path_rows,
            "path_resolution": (
                "RELOCATE_PROJECT.sh performs a bounded textual replacement in "
                "a cloned project. BOOTSTRAP.sh invokes it after asset restore."
            ),
        },
    )
    write_json(
        ROOT / "PROJECT_DEPENDENCY_GRAPH.json",
        {
            "schema": "TAIHE-SENTRY-DEPENDENCY-GRAPH-001",
            "generated_at": now,
            "git_commit": commit,
            "remote": remote,
            "scene_dependencies": graph,
            "external_sources": {
                "robot_private_assets": {
                    "url": ROBOT_ASSET_REMOTE,
                    "visibility": "private",
                    "rights": "authorized reviewed mechanical subset",
                },
                "official_field": {
                    "url": FIELD_RELEASE,
                    "checksums_url": FIELD_SUMS,
                    "rights": "DJI / RoboMaster source terms; linked, not re-uploaded",
                },
                "opencalib": {
                    "local_source": str(OPENCALIB),
                    "upstream": "PJLab-ADG/SensorsCalibration",
                    "commit": "7fe8d46caac040cbcd89cc65e79e5519df01bcd4",
                    "license": "Apache-2.0",
                },
                "isaac_sim": {
                    "required": "6.0.1-compatible installation",
                    "local_reference": str(ISAAC_ROOT),
                    "not_bundled": True,
                },
            },
            "large_archives": backup_manifest.get("packages", {}),
        },
    )
    write_json(ROOT / "VERSION_MANIFEST.json", {
        "schema": "TAIHE-SENTRY-VERSION-MANIFEST-001",
        "generated_at": now,
        "versions": versions,
    })
    write_json(ROOT / "docs/history/root_handoff/HISTORICAL_ARTIFACTS.json", {
        "schema": "TAIHE-SENTRY-HISTORICAL-ARTIFACTS-001",
        "generated_at": now,
        "policy": (
            "Git preserves runnable source and reports. A separate historical "
            "source archive references large assets instead of duplicating them."
        ),
        "versions": versions,
        "release_assets": backup_manifest.get("packages", {}),
        "reviewed_release_assets": remote_packages.get("assets", {}),
    })
    write_json(ROOT / "docs/history/root_handoff/SECRET_SCAN_RESULT.json", scan)
    write_json(ROOT / "docs/history/root_handoff/LARGE_FILE_AUDIT.json", {
        "schema": "TAIHE-SENTRY-LARGE-FILE-AUDIT-001",
        "generated_at": now,
        "repository_tracked_logical_bytes": sum(
            file_size(ROOT / row)
            for row in (git_output("ls-files") or "").splitlines()
            if (ROOT / row).is_file()
        ),
        "release_assets": [
            {
                "name": name,
                "path": row.get("path"),
                "size_bytes": row.get("size_bytes"),
                "sha256": row.get("sha256"),
                "recommended_transport": "GitHub Release",
            }
            for name, row in backup_manifest.get("packages", {}).items()
        ],
        "excluded_from_ordinary_git": [
            "maps/", "videos/*.mp4", "runs/", "headless_runs/",
            "gui_runs/", "ros2_ws/build/", "ros2_ws/install/",
            "ros2_ws/log/", "Engineering_Backups/",
        ],
    })
    write_json(ROOT / "docs/history/root_handoff/CURRENT_STATE.json", {
        "schema": "TAIHE-SENTRY-CURRENT-STATE-001",
        "generated_at": now,
        "version": "V015.3",
        "handoff_classification": "DEVELOPMENT_HANDOFF_PRE_RELEASE_PARTIAL_ACCEPTANCE",
        "git_commit": commit,
        "git_branch": git_output("rev-parse", "--abbrev-ref", "HEAD"),
        "remote": remote,
        "overall_status": status.get("overall_status"),
        "official_release_eligible": False,
        "v015_4_started": False,
        "runtime": status.get("runtime_final", {}),
        "key_metrics": final.get("key_metrics", {}),
        "open_failures": [
            "full-field occupancy coverage",
            "full-field time synchronization",
            "camera writer/new-frame throughput",
            "swerve timeout-stop",
        ],
        "blocked": [
            "independent dynamic pixel correspondence",
            "real hardware calibration",
            "native SolidWorks source absent",
            "cross-device verification absent",
        ],
    })
    write_json(ROOT / "docs/history/root_handoff/PROJECT_STATUS.json", {
        "schema": "TAIHE-SENTRY-PROJECT-STATUS-001",
        "generated_at": now,
        "state": status.get("overall_status"),
        "handoff_classification": "DEVELOPMENT_HANDOFF_PRE_RELEASE_PARTIAL_ACCEPTANCE",
        "git_commit": commit,
        "active_task": queue["priority_order"][0],
        "task_matrix": "TEST_MATRIX.json",
        "task_queue": "project_memory/TASK_QUEUE.json",
        "checkpoint": "project_memory/CHECKPOINT.json",
    })
    write_json(ROOT / "project_memory/TASK_QUEUE.json", queue)
    write_json(ROOT / "project_memory/ACCEPTANCE_CRITERIA.json", {
        "schema": "TAIHE-SENTRY-ACCEPTANCE-CRITERIA-001",
        "source": "config/V015_2_ACCEPTANCE_CRITERIA.json",
        "frozen": load(ROOT / "config/V015_2_ACCEPTANCE_CRITERIA.json"),
        "rule": "Never lower these thresholds after observing a failure.",
    })
    write_json(ROOT / "project_memory/CHECKPOINT.json", {
        "schema": "TAIHE-SENTRY-CHECKPOINT-001",
        "updated_at": now,
        "version": "V015.3",
        "git_commit": commit,
        "scene_hashes": status.get("scene_hashes"),
        "task_id": queue["priority_order"][0],
        "completed": [
            "V015.3 partial acceptance evidence",
            "portable same-host migration",
            "remote handoff context",
        ],
        "next_task": "P0-01",
        "next_action": "Revise timeout-stop behavior and run the focused swerve matrix.",
        "unsynced": True,
    })
    write_json(ROOT / "project_memory/CURRENT_STATE.json", load(ROOT / "docs/history/root_handoff/CURRENT_STATE.json"))
    write(
        ROOT / "project_memory/PROJECT_CONTEXT.md",
        f"""# Project Context

## Mission

Team TaiHe's RoboMaster 2027 autonomous sentry is developed in Isaac Sim 6.0.1
with ROS 2 Jazzy. The current line ends at V015.3. V015.4 development has not
started. The robot uses an 11-link and 10-active-DOF four-swerve chassis,
center yaw/pitch gimbal, industrial camera, RTX MID-360S engineering surrogate,
and MID-360S IMU.

## Architecture

- `ros2_ws/src/sentry_fusion`: camera/LiDAR synchronization, strict dual-time
  TF, projection, sparse depth, colored cloud, and visibility states.
- `ros2_ws/src/sentry_slam`: frame-level LiDAR ICP with IMU/wheel prediction,
  real scan-to-keyframe loop candidates, SE(2) pose graph, 3D map, and
  log-odds occupancy grid.
- `tools/v014_motion_runtime.py`: four-swerve and gimbal controls in the Isaac
  process.
- `tools/v015_3_manager.sh`: bounded mode and process ownership manager.
- `scenes/`: fusion, mapping, and OpenCalib scene layers.
- `config/`: sensor, swerve, calibration, TF, and runtime contracts.
- `maps/`: accepted 152-keyframe V015.3 map and pose graph.

The estimator does not consume simulation Ground Truth. RTX LiDAR is a rotary
surrogate and has no trustworthy per-point timestamps; no point-wise deskew is
claimed.

## Interfaces

Core inputs are `/sentry/cmd_vel`, `/sentry/camera/image_raw`,
`/sentry/camera/camera_info`, `/sentry/lidar/points`, `/sentry/imu`,
`/sentry/joint_states`, `/tf`, `/tf_static`, and `/clock`.

Core outputs are `/sentry/odom`, `/sentry/slam/odom`, `/map`,
`/sentry/fusion/lidar_projection/image`,
`/sentry/fusion/projection_only/image`,
`/sentry/fusion/sparse_depth/image`,
`/sentry/fusion/sparse_depth/mask`, `/sentry/fusion/colored_points`,
`/sentry/fusion/camera_visible_points`, and
`/sentry/fusion/lidar_projection/stats`.

## Current Limitations

Full-field coverage, timestamp matching, camera throughput, and timeout-stop
remain open. Dynamic pixel accuracy and real-hardware calibration are blocked.
See `BLOCKERS.md`.
""",
    )
    write(
        ROOT / "project_memory/DEVELOPMENT_HISTORY.md",
        """# Development History

## V013

Established the sensor scene, 11-link/10-DOF robot, standard ROS 2 TF,
camera/LiDAR/IMU streams, colored LiDAR points, RViz2 display, rosbag2 record
and replay. Hardware variant and real calibration remained unresolved.

## V014

Added the persistent four-swerve control runtime, 10-joint feedback,
wheel-derived odometry, timeout braking, emergency stop, synchronized RViz
RobotModel, and a ten-minute control soak.

## V014-3V3

Integrated the official RMUL 2027 3V3 field, validated field collisions and
multi-direction motion, and added initial simulated intrinsic/extrinsic
calibration and dynamic projection.

## V014.1

Raised the planar command limit to 0.5 m/s, tuned wheel speed limits and slip
compensation, added global steering alignment, increased RTX ray density, and
completed bounded bag/replay performance work. Wall-clock camera and fusion
rates remained below target.

## V014.2

Added native OpenCalib board import, simulated camera intrinsics, independent
LiDAR-camera extrinsics, complete four-swerve acceptance, first-person fusion,
and acceptance videos. Hardware calibration stayed blocked.

## V015

Introduced the explicitly frame-level LiDAR-ICP + IMU/wheel SLAM baseline,
pose graph, loop closure, 3D map, 2D occupancy, save/reload, and evaluation.

## V015.1

Added headless-first modes, full LiDAR-camera projection products, sparse
depth, colored cloud, lightweight camera monitor, background video, and
performance comparison. Mapping/fusion resource use was separated.

## V015.2

Added stricter temporal work, historical pose graph optimization, physical
occlusion tests, expanded maps, restart regressions, cleanup, and portable
same-path migration. Technical gates still failed or were blocked.

## V015.3

Diagnosed the occupancy-history rebuild defect; corrected occlusion pixel
orientation; saved pose before/after results against independent synchronized
Ground Truth; performed LiDAR scan A/B; completed a 38.34 m real PhysX route,
camera monitor close validation, 600 s motion soak, formal-map overwrite
protection, source CAD discovery, and different-path backup migration.

The final classification is Development Handoff / Pre-release / Partial
Acceptance. It is not a stable release.
""",
    )
    write(
        ROOT / "project_memory/DECISION_LOG.md",
        """# Decision Log

## D001 - Keep Ground Truth isolated

Ground Truth is evaluation-only. It is not used in SLAM prediction, mapping,
loop closure, or pose-graph constraints. This avoids self-confirming metrics.

## D002 - Use frame-level LiDAR ICP

The RTX MID-360S has no trustworthy per-point time. A frame-level
LiDAR-ICP/IMU/wheel baseline is therefore used instead of claiming Point-LIO
or point-wise deskew.

## D003 - Use SE(2) pose graph

The accepted route is planar. SE(2) with SciPy `least_squares` and `soft_l1`
is retained as a transparent baseline. It must not be described as full
six-DOF factor-graph SLAM.

## D004 - Use log-odds ray occupancy

Only actual sensor rays update FREE/OCCUPIED cells. Unknown remains unknown;
CAD and Ground Truth never fill the occupancy map.

## D005 - Use headless modes

HEADLESS_MAPPING disables camera/fusion. HEADLESS_FUSION preserves actual RTX
camera and LiDAR. GUI and RViz are inspection-only clients.

## D006 - Strict dual-time TF

Projection composes camera at image time with LiDAR at cloud time through the
continuous odom frame. Strict mode rejects approximate stale fallback.

## D007 - Preserve map history

Only mapping-mode shutdown saves the formal map. A small-session save cannot
overwrite a larger historical keyframe map.

## D008 - No unauthorized remote assets

Robot assets use the existing reviewed private asset repository. The official
RMUL2027 field is downloaded from its public release and is not re-uploaded.
Hardware documents and assets without redistribution authorization remain
local-only and are listed as restrictions.
""",
    )
    write(
        ROOT / "project_memory/KNOWN_ISSUES.md",
        """# Known Issues

## Open Technical Work

1. P0-01: swerve `timeout_stop` still fails.
2. P0-02: full-field timestamp matching is below 95%.
3. P0-03: frozen-region occupancy coverage is about 22.17%, below 90%.
4. P1-05: current camera wall-clock new-frame rate is about 0.80 Hz and the
   historical restart mean is about 1.09 Hz, below 5 Hz.
5. P1-07: dynamic pixel RMS is blocked without independent moving truth.
6. P2-09: a physically safe multi-region route is not established.
7. P2-12: cross-device recovery remains not tested.
8. P2-13: real hardware calibration data is unavailable.
9. P2-14: native SLDASM/SLDPRT files are not present.

## Resolved

- Keyframe-history occupancy rebuild on load/save.
- Non-mapping shutdown overwriting the formal map.
- Occlusion verifier pixel-orientation association.
- Relative camera-LiDAR depth mismatch due incorrect reference orientation.

## Historical Evidence

Preserve `runs/occlusion/failures/`,
`runs/occupancy_root_cause/failures/`, and all V015.2 failure receipts.
""",
    )
    write(
        ROOT / "project_memory/NEXT_ACTION.md",
        """# Next Action

Start with `P0-01`, then `P0-02`, then `P0-03`.

## P0-01 - Timeout-stop repair

1. Reproduce `timeout_stop=false` with
   `python3 tools/run_v014_1_swerve_dynamic_test.py`.
2. Trace the 0.25 s command timeout through
   `tools/v014_motion_runtime.py`; verify applied Twist, wheel targets, actual
   wheel rates, and PhysX root twist at the timeout boundary.
3. Fix the state transition without changing the frozen maximum planar
   command of 0.5 m/s.
4. Run the full directional, stop, timeout-stop, and emergency-stop matrix at
   least three times.
5. Save machine receipts and a Chinese report; update this queue and checkpoint.

Do not begin V015.4 navigation work.
""",
    )
    write(
        ROOT / "project_memory/RECOVERY_GUIDE.md",
        """# Recovery Guide

## From a new computer

1. Install Ubuntu 24.04, ROS 2 Jazzy and a compatible Isaac Sim 6.0.1 toolchain.
2. Install `git`, Git LFS, `gh`, `colcon`, CMake, GCC, Python 3.12, FFmpeg.
3. Authenticate the user's own GitHub account. Do not copy credentials.
4. Clone the private project repository:
   `https://github.com/xkddyl/Team-TaiHe-Sentry.git`.
5. Run `./BOOTSTRAP.sh --download-assets`.
6. Run `./CHECK_ENVIRONMENT.sh` and `./CHECK_PROJECT_STATE.sh`.
7. Read `project_memory/NEXT_ACTION.md`.

`BOOTSTRAP.sh` obtains:

- reviewed robot assets from the existing private asset repository;
- the official RMUL2027 simulator release from `hxyulin/rm-map-tools`;
- OpenCalib compatibility data from this project's Release;
- current maps and acceptance data from this project's Release.

The bootstrap verifies SHA-256 and performs path relocation. It does not copy
the old username or directory structure.

## Same-host recovery test

Use a new empty directory and only the GitHub remote plus downloaded Release
assets. Never read required assets from the original V015.3 directory.

## Limits

Same-host different-path recovery is not cross-device recovery. Isaac Sim
licensing, GPU compatibility, and vendor hardware remain operator-supplied.
""",
    )
    write(
        ROOT / "project_memory/PROJECT_CONTEXT.md",
        (ROOT / "project_memory/PROJECT_CONTEXT.md").read_text(encoding="utf-8"),
    )
    write(
        ROOT / "docs/history/root_handoff/HISTORICAL_VERSION_INDEX.md",
        "# Historical Version Index\n\n"
        + "\n".join(
            f"- **{row['version']}**: `{row['directory']}`; status "
            f"`{row['status']}`; scene `{row['scene']}`; restore entry: "
            f"{row['restore_entry']}."
            for row in versions
        ),
    )
    write(
        ROOT / "docs/history/root_handoff/TASKS.md",
        "\n".join(
            f"| {task['id']} | {task['title']} | {task['priority']} | "
            f"{task['status']} | {task['acceptance']} |"
            for task in queue["tasks"]
        ).join(
            [
                "| ID | Task | Priority | Status | Completion gate |\n"
                "|---|---|---|---|---|\n",
                "\n\nNo task is assigned to a person. Execute in ID priority order.\n",
            ]
        ),
    )
    write(
        ROOT / "docs/history/root_handoff/ARCHITECTURE.md",
        """# Architecture

The current system is an Isaac Sim + ROS 2 simulation stack.

- Sensor scene: robot, four swerve modules, yaw/pitch, camera, RTX LiDAR,
  IMU, and RMUL2027 3V3 field.
- Control: in-process PhysX articulation control with four-wheel alignment,
  rate limits, timeout braking, emergency stop, wheel odometry, and gimbal
  controls.
- Fusion: strict camera/LiDAR timestamps, odom-based double-time transform,
  calibrated projection, Z-buffer/silhouette visibility, sparse depth,
  colored cloud, and statistics.
- SLAM: frame-level LiDAR ICP, IMU/wheel prediction, keyframes, real scan loop
  candidates, SE(2) pose graph, 3D map, and ray/log-odds 2D occupancy.
- Runtime: headless-first modes, project-owned PID files, bounded stop, and
  formal-map overwrite protection.
""",
    )
    write(
        ROOT / "docs/history/root_handoff/CHANGELOG.md",
        """# Changelog

## V015.3 Development Handoff - 2026-11-28

- Occupancy keyframe-history rebuild and per-keyframe audit.
- Corrected physical-occlusion pixel orientation and visibility classifier.
- Pose-graph before/after ATE, RPE, and map geometry against synchronized
  independent Ground Truth.
- Same-pose LiDAR scan-property A/B without changing installation.
- Current 38.34 m real PhysX route and 600 s segmented-motion soak.
- Formal-map overwrite protection.
- Source STEP inventory and protected archive membership check.
- Different-path archive extraction, ROS rebuild, and headless smoke PASS.
- Development handoff repository, persistent engineering memory, and disaster
  recovery entry points.
""",
    )
    write(
        ROOT / "docs/history/root_handoff/QUICK_START_CN.md",
        """# V015.3 快速启动

首次恢复：

```bash
./BOOTSTRAP.sh --download-assets
./CHECK_ENVIRONMENT.sh
./CHECK_PROJECT_STATE.sh
```

建图：

```bash
./START_V015_3_HEADLESS_MAPPING.sh
```

雷视融合：

```bash
./START_V015_3_HEADLESS_FUSION.sh
./OPEN_V015_3_CAMERA_MONITOR.sh
```

状态和安全停止：

```bash
./CHECK_V015_3_STATUS.sh
./STOP_V015_3_ALL.sh
```

继续开发前先读：

- `AGENTS.md`
- `project_memory/CURRENT_STATE.json`
- `project_memory/TASK_QUEUE.json`
- `project_memory/CHECKPOINT.json`
- `project_memory/NEXT_ACTION.md`
""",
    )
    write(
        ROOT / "RESTRICTED_ASSETS.md",
        """# Restricted Assets

## Not uploaded by this project

- `SENTRY_ASSETS_BACKUP.tar.zst`: contains robot, official field and vendor
  material as one combined local archive with unresolved mixed rights.
- Livox manuals and vendor PDFs.
- Full RMUL2027 arena archive copies.
- Any private team mechanical drawing beyond the already approved private
  `sentry-simulation-assets` subset.

## Approved remote substitutions

- Reviewed robot subset:
  `https://github.com/xkddyl/sentry-simulation-assets` (private).
- Official field simulator:
  `https://github.com/hxyulin/rm-map-tools/releases/tag/rm2027-assets-20261015`.
- OpenCalib base:
  `PJLab-ADG/SensorsCalibration` at
  `7fe8d46caac040cbcd89cc65e79e5519df01bcd4`, Apache-2.0.

## Recovery consequence

No runtime source uses the combined local asset archive after bootstrap.
Unauthorized vendor files remain an operator-provided optional archive and
are not needed for algorithmic execution.
""",
    )
    write_json(
        ROOT / "DEPENDENCY_MANIFEST.json",
        {
            "schema": "TAIHE-SENTRY-DEPENDENCY-MANIFEST-001",
            "generated_at": now,
            "os": platform.platform(),
            "python": platform.python_version(),
            "ros_distro": "jazzy",
            "rmw_implementation": "rmw_fastrtps_cpp",
            "ros_domain_id": 57,
            "isaac_sim": {
                "version": "6.0.1-rc.7+release.42383.32955d8d.gl",
                "toolchain_root_at_last_run": str(ISAAC_ROOT),
                "location_is_relocatable": True,
                "required_environment_variable": "ISAAC_SIM_ROOT",
            },
            "nvidia_driver": "595.99.02",
            "gpu": "NVIDIA GeForce RTX 4060 Laptop GPU 8188 MiB",
            "requirements_file": "requirements.lock",
            "ros_packages": ["rclpy", "sensor_msgs", "tf2_ros", "tf2_msgs",
                             "nav_msgs", "geometry_msgs", "visualization_msgs",
                             "rosgraph_msgs", "std_msgs", "std_srvs"],
            "system_tools": ["git", "gh", "git-lfs", "colcon", "cmake",
                             "gcc", "ffmpeg", "pdftoppm", "pdfinfo",
                             "unzip", "zstd", "rsync"],
        },
    )
    write(
        ROOT / "requirements.lock",
        "\n".join(
            [
                "numpy==1.26.4",
                "scipy==1.11.4",
                "PyYAML==6.0.1",
                "matplotlib==3.6.3",
                "psutil==5.9.8",
                "opencv-python-headless==4.13.0.90",
            ]
        ),
    )
    write(
        ROOT / "ros-dependencies.txt",
        "\n".join(
            [
                "rclpy",
                "sensor_msgs",
                "sensor_msgs_py",
                "geometry_msgs",
                "nav_msgs",
                "rosgraph_msgs",
                "std_msgs",
                "std_srvs",
                "tf2_ros",
                "tf2_msgs",
                "visualization_msgs",
                "ros2launch",
            ]
        ),
    )
    write(
        ROOT / "docs/history/root_handoff/ENVIRONMENT_REFERENCE.md",
        """# Environment Reference

Validated environment:

- Ubuntu 24.04.5 LTS
- Python 3.12
- ROS 2 Jazzy
- RMW Fast DDS C++ (`rmw_fastrtps_cpp`)
- ROS domain 57
- Isaac Sim 6.0.1-rc.7-compatible installation
- NVIDIA driver 595.99.02
- RTX 4060 Laptop GPU, 8 GiB
- GCC 13.3, CMake 3.28
- NumPy 1.26.4, SciPy 1.11.4, OpenCV 4.13 headless,
  PyYAML 6.0.1, Matplotlib 3.6.3

Isaac Sim, CUDA, drivers and ROS are not stored in Git. Install a compatible
toolchain according to NVIDIA/vendor licensing, then set `ISAAC_SIM_ROOT`.
If Isaac Sim cannot run, CPU-only source, map and report work remains
available, but physical/RTX acceptance cannot be claimed.
""",
    )
    write(
        ROOT / "LICENSE_STATUS.md",
        """# License and Redistribution Status

- Project integration source: `Proprietary-Local-Project` unless later
  relicensed by the rights holder.
- `sentry_slam` package metadata: Apache-2.0.
- OpenCalib derivative data: upstream SensorsCalibration Apache-2.0 at pinned
  commit `7fe8d46caac040cbcd89cc65e79e5519df01bcd4`.
- Reviewed robot assets: previously authorized private repository subset;
  no blanket redistribution rights asserted.
- RMUL2027 field: DJI/RoboMaster source terms. Recovery downloads the official
  public release and does not mirror it in this Git repository.
- Vendor manuals and hardware documents: not uploaded.
""",
    )
    print(json.dumps({
        "status": "HANDOFF_CONTEXT_BUILT",
        "version_count": len(versions),
        "usd_resolved": len(graph["resolved_files"]),
        "usd_unresolved": len(graph["unresolved"]),
        "secret_scan": scan["status"],
        "tasks": len(queue["tasks"]),
    }))


if __name__ == "__main__":
    main()
