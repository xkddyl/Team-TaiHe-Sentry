#!/usr/bin/env python3
"""Create V015.3 artifact manifest and SHA-256 sums."""

from __future__ import annotations

import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT.parent / "S-ROS-FUSION-01-V015-2"
BACKUPS = Path("/home/xkddyl/RoboMaster/Engineering_Backups")


def sha256(path: Path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def add(path: Path, kind: str, entries, seen):
    path = path.resolve()
    if path in seen or not path.is_file():
        return
    seen.add(path)
    entries.append(
        {
            "path": str(path),
            "kind": kind,
            "size_bytes": path.stat().st_size,
            "sha256": sha256(path),
        }
    )


def main():
    entries = []
    seen = set()
    for name in (
        "README.md",
        "AGENTS.md",
        "ENGINEERING_REPORT_POLICY.md",
        "STATUS.json",
        "TEST_MATRIX.json",
        "HANDOFF.md",
        "BLOCKERS.md",
        "ENGINEERING_ASSUMPTIONS.json",
        "NIGHT_RUN_PROGRESS.json",
        "REPORT_INDEX.md",
        "REPORT_INDEX.json",
        "VIDEO_INDEX.md",
        "MAP_INDEX.md",
        "CALIBRATION_INDEX.md",
        "GITHUB_UPLOAD_MANIFEST.json",
        "GITHUB_RELEASE_STATUS.json",
    ):
        add(ROOT / name, "native", entries, seen)
    for pattern in ("*.sh",):
        for path in sorted(ROOT.glob(pattern)):
            add(path, "native", entries, seen)
    for directory in (
        "reports",
        "videos",
        "maps",
        "calibration",
        "config",
        "scenes",
        "models",
        "tools",
        "ros2_ws/src",
        "baseline_v015_2",
        "maintenance",
    ):
        base = ROOT / directory
        if not base.exists():
            continue
        for path in sorted(base.rglob("*")):
            if (
                path.is_file()
                and "__pycache__" not in path.parts
                and path.suffix not in {".pyc", ".tmp"}
            ):
                add(path, "native", entries, seen)
    for directory in (
        "runs/final",
        "runs/headless_validation",
        "runs/full_field_mapping",
        "runs/occupancy_root_cause",
        "runs/occupancy_mapping",
        "runs/pose_graph_truth_eval",
        "runs/occlusion",
        "runs/occlusion_root_cause",
        "runs/lidar_scan_ab",
        "runs/cad_inventory",
        "runs/map_save_safety",
        "runs/camera_performance",
        "runs/v014_1_speed",
        "runs/v014_1_dynamic",
        "runs/v015_imu",
        "runs/v015_relocalization",
        "runs/tf_audit",
        "runs/v015_2_motion_soak",
        "runs/shutdown_validation",
        "runs/portable_migration",
    ):
        base = ROOT / directory
        if not base.exists():
            continue
        for path in sorted(base.rglob("*")):
            if path.is_file() and "__pycache__" not in path.parts:
                add(path, "native", entries, seen)
    inherited_receipts = (
        BASE / "runs/robot_model/MODEL_VERIFY.json",
        BASE / "runs/lidar_geometry/RESULT.json",
        BASE / "runs/camera_performance/REGRESSION_RESULT.json",
        BASE / "runs/dynamic_projection_accuracy/RESULT.json",
        BASE / "runs/v015_2_dynamic_fusion/v015_2_dynamic_session_001/SYNC_VALIDATION.json",
        BASE / "runs/v015_2_motion_soak/RESULT.json",
        BASE / "runs/shutdown_validation/RESULT.json",
    )
    for path in inherited_receipts:
        add(path, "inherited_frozen_baseline", entries, seen)
    for path in sorted(BACKUPS.glob("SENTRY_*")):
        if path.is_file():
            add(path, "protected_backup", entries, seen)
    manifest = {
        "schema": "S-ROS-FUSION-01-V015-3-ARTIFACT-MANIFEST-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "project": str(ROOT),
        "artifact_count": len(entries),
        "total_size_bytes": sum(row["size_bytes"] for row in entries),
        "artifacts": entries,
    }
    (ROOT / "ARTIFACT_MANIFEST.json").write_text(
        json.dumps(manifest, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    sum_rows = []
    for path in sorted(
        item
        for item in ROOT.rglob("*")
        if item.is_file()
        and item.name != "SHA256SUMS"
        and ".git" not in item.parts
        and "headless_runs" not in item.parts
        and "__pycache__" not in item.parts
        and "ros2_ws/build" not in item.parts
        and "ros2_ws/install" not in item.parts
        and "ros2_ws/log" not in item.parts
    ):
        sum_rows.append(f"{sha256(path)}  {path.relative_to(ROOT)}")
    (ROOT / "SHA256SUMS").write_text(
        "\n".join(sum_rows) + "\n", encoding="utf-8"
    )
    print(json.dumps({
        "status": "V015_3_ARTIFACT_MANIFEST_COMPLETE",
        "artifacts": len(entries),
        "sha256_entries": len(sum_rows),
    }))


if __name__ == "__main__":
    main()
