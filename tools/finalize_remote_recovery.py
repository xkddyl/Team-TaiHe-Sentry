#!/usr/bin/env python3
"""Evaluate the isolated GitHub-based disaster recovery run."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/remote_recovery"


def load(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {} if default is None else default


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def scan_old_dependencies(recovery, asset_root):
    active = [
        recovery / "config",
        recovery / "scenes",
        recovery / "ros2_ws/src",
        recovery / "scripts",
        recovery / "assets/field/rmul2027_arena.usda",
    ]
    active_files = []
    for item in active:
        if item.is_file():
            active_files.append(item)
        elif item.is_dir():
            active_files.extend(item.rglob("*"))
    active_files.extend(
        [
            recovery / "BOOTSTRAP.sh",
            recovery / "SETUP_ENVIRONMENT.sh",
            recovery / "CHECK_ENVIRONMENT.sh",
            recovery / "CHECK_PROJECT_STATE.sh",
            recovery / "START_V015_3_HEADLESS_MAPPING.sh",
            recovery / "START_V015_3_HEADLESS_FUSION.sh",
            recovery / "STOP_V015_3_ALL.sh",
            recovery / "CHECK_V015_3_STATUS.sh",
        ]
    )
    for asset_path in (
        asset_root / "upstream",
        asset_root / "robot",
        asset_root / "field",
        asset_root / "opencalib",
    ):
        if asset_path.exists():
            active_files.extend(asset_path.rglob("*.usda"))
            active_files.extend(asset_path.rglob("*.usd"))
            active_files.extend(asset_path.rglob("*.usdc"))
    old_prefixes = (
        "/home/" + "xkddyl/RoboMaster/Sentinel/",
        "/home/" + "xkddyl/RmNature/",
        "/home/" + "xkddyl/RoboMaster/OpenCalib_Isaac",
    )
    offending = []
    for path in sorted(set(active_files)):
        if not path.is_file() or path.is_symlink():
            continue
        if path.name in {
            "RELOCATE_PROJECT.sh",
            "audit_portable_paths.py",
            "finalize_remote_recovery.py",
        }:
            continue
        if path.name.endswith((".local.yaml", ".local.yml")):
            continue
        try:
            text = path.read_text(encoding="utf-8")
        except (OSError, UnicodeDecodeError):
            continue
        matches = [prefix for prefix in old_prefixes if prefix in text]
        if matches:
            offending.append(
                {
                    "path": str(path.relative_to(recovery)),
                    "prefixes": matches,
                }
            )
    return offending


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--recovery-root", type=Path, required=True)
    args = parser.parse_args()
    rr = args.recovery_root.resolve()
    project = rr / "Team-TaiHe-Sentry"
    OUTPUT.mkdir(parents=True, exist_ok=True)
    final_status = load(rr / "final_stopped_status.json")
    mapping_status = load(rr / "mapping_status.json")
    fusion = load(rr / "fusion_snapshot_yaw.json")
    bootstrap_log = (rr / "bootstrap_assets_retry.log").read_text(
        encoding="utf-8", errors="replace"
    )
    build_log = (rr / "rebuild_after_root_fix.log").read_text(
        encoding="utf-8", errors="replace"
    )
    map_dir = project / "maps/rmul2027_3v3_v015_3"
    keyframes = load(map_dir / "keyframes/keyframes.json")
    pose_graph = load(map_dir / "pose_graph.json")
    restored_stage = load(
        project / "runs/remote_recovery/STAGE_AUDIT.json"
    )
    env = {}
    for line in (project / ".env").read_text(encoding="utf-8").splitlines():
        if "=" in line and not line.lstrip().startswith("#"):
            key, value = line.split("=", 1)
            env[key] = value
    asset_root = Path(
        os.environ.get("SENTRY_ASSET_ROOT", env.get("SENTRY_ASSET_ROOT", ""))
    ).resolve()
    runtime_asset_audit = load(
        asset_root / "upstream/RUNTIME_REFERENCE_AUDIT.json"
    )
    old_dependencies = scan_old_dependencies(project, asset_root)
    commit = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        cwd=project,
        text=True,
        capture_output=True,
        check=True,
    ).stdout.strip()
    remote = subprocess.run(
        ["git", "remote", "get-url", "origin"],
        cwd=project,
        text=True,
        capture_output=True,
        check=True,
    ).stdout.strip()
    fusion_stats = fusion.get("stats", {})
    checks = {
        "remote_clone_used": remote == (
            "https://github.com/xkddyl/Team-TaiHe-Sentry.git"
        ),
        "release_assets_hash_verified": "OK" in bootstrap_log
        and "FAILED" not in bootstrap_log,
        "runtime_asset_reference_audit": (
            runtime_asset_audit.get("status") == "PASS"
            and int(runtime_asset_audit.get("old_path_hit_count", -1)) == 0
            and int(
                runtime_asset_audit.get("unresolved_reference_count", -1)
            ) == 0
        ),
        "robot_lfs_verified": "Git LFS fsck OK" in bootstrap_log,
        "official_field_hash_verified": "rm2027-simulators.zip: OK" in bootstrap_log,
        "ros_workspace_rebuilt": (
            "Summary: 2 packages finished" in build_log
        ),
        "formal_map_restored": len(keyframes) == 152,
        "pose_graph_restored": len(pose_graph.get("edges", [])) == 215,
        "mapping_smoke_running": (
            mapping_status.get("overall") == "RUNNING"
        ),
        "fusion_smoke_running": (
            fusion_stats.get("state") == "FUSION_OK"
            and int(fusion_stats.get("camera_visible_point_count", 0)) > 0
        ),
        "restored_stage_geometry": (
            restored_stage.get("status") == "PASS"
            and int(restored_stage.get("field_collision_count", 0)) >= 8
        ),
        "strict_tf": (
            fusion_stats.get("strict_temporal_mode") is True
            and fusion_stats.get("approximate_fallback_lookups") == 0
        ),
        "no_old_computer_active_dependency": not old_dependencies,
        "final_state_stopped": final_status.get("overall") == "STOPPED",
    }
    result = {
        "schema": "TAIHE-SENTRY-REMOTE-RECOVERY-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "REMOTE_CLEAN_RECOVERY_PASS"
            if all(checks.values())
            else "REMOTE_CLEAN_RECOVERY_FAIL"
        ),
        "scope": (
            "Same host, new empty directory. Required project and asset bytes "
            "were obtained from GitHub remote repositories/releases. Local "
            "software installations were reused, as allowed."
        ),
        "cross_device_recovery": "NOT_TESTED",
        "repository": remote,
        "remote_commit": commit,
        "recovery_root": str(rr),
        "formal_map": {
            "keyframe_count": len(keyframes),
            "edge_count": len(pose_graph.get("edges", [])),
            "keyframe_sha256": sha256(
                map_dir / "keyframes/keyframes.json"
            ),
            "pose_graph_sha256": sha256(map_dir / "pose_graph.json"),
        },
        "runtime_asset_reference_audit": runtime_asset_audit,
        "mapping_smoke": mapping_status,
        "fusion_smoke": {
            "state": fusion_stats.get("state"),
            "visibility_products": [
                "/sentry/fusion/lidar_projection/image",
                "/sentry/fusion/projection_only/image",
                "/sentry/fusion/sparse_depth/image",
                "/sentry/fusion/sparse_depth/mask",
                "/sentry/fusion/colored_points",
                "/sentry/fusion/camera_visible_points",
                "/sentry/fusion/lidar_projection/stats",
            ],
            "camera_visible_point_count": fusion_stats.get(
                "camera_visible_point_count"
            ),
            "sparse_depth_valid_pixels": fusion_stats.get(
                "sparse_depth_valid_pixels"
            ),
            "tf_quality_camera": fusion_stats.get("tf_quality_camera"),
            "tf_quality_lidar": fusion_stats.get("tf_quality_lidar"),
            "approximate_fallback_lookups": fusion_stats.get(
                "approximate_fallback_lookups"
            ),
        },
        "final_runtime": final_status,
        "old_dependency_scan": {
            "status": "PASS" if not old_dependencies else "FAIL",
            "offending_files": old_dependencies,
        },
        "checks": checks,
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    (ROOT / "docs/history/root_handoff/REMOTE_RECOVERY_RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    checkpoint = {
        "schema": "TAIHE-SENTRY-REMOTE-CHECKPOINT-INDEX-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "repository": remote,
        "release_tag": os.environ.get(
            "SENTRY_RELEASE_TAG", "v015.3-handoff.2"
        ),
        "tested_remote_commit": commit,
        "recovery_status": result["status"],
        "cross_device_recovery": "NOT_TESTED",
        "runtime_asset_reference_audit": runtime_asset_audit,
        "formal_map": result["formal_map"],
        "checkpoint_role": (
            "Authoritative same-host, new-directory recovery from GitHub "
            "source and Release assets."
        ),
    }
    (ROOT / "docs/history/root_handoff/REMOTE_CHECKPOINT_INDEX.json").write_text(
        json.dumps(checkpoint, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    for source, name in (
        (rr / "bootstrap_assets_retry.log", "BOOTSTRAP.log"),
        (rr / "build.log", "ROS_BUILD.log"),
        (rr / "rebuild_after_root_fix.log", "ROS_REBUILD.log"),
        (rr / "mapping_status.json", "MAPPING_STATUS.json"),
        (rr / "headless_fusion_start.log", "FUSION_START.log"),
        (rr / "headless_fusion_retry.log", "FUSION_RETRY.log"),
        (rr / "fusion_snapshot.json", "FUSION_SNAPSHOT.json"),
        (rr / "fusion_snapshot_yaw.json", "FUSION_SNAPSHOT_YAW.json"),
        (rr / "final_stopped_status.json", "FINAL_STOPPED_STATUS.json"),
        (
            project / "runs/remote_recovery/STAGE_AUDIT.json",
            "RESTORED_STAGE_AUDIT.json",
        ),
    ):
        if source.is_file():
            shutil.copy2(source, OUTPUT / name)
    print(json.dumps(result))


if __name__ == "__main__":
    main()
