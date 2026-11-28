#!/usr/bin/env python3
"""Inventory V015.2 disk use without deleting protected or historical data."""

from __future__ import annotations

import hashlib
import json
import shutil
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/resource_audit/RESULT.json"
PROTECTED = {
    "v015_scene": ROOT.parent
    / "S-ROS-FUSION-01-V015/scenes/Sentry_V015_RMUL2027_3V3.usda",
    "field_scene": Path(
        "/home/xkddyl/RmNature/project/RMUL2027_IsaacSim_PreRL_Starter/"
        "RMUL2027_IsaacSim_PreRL/scenes/rmul2027_arena.usda"
    ),
}


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    files = [
        path
        for path in ROOT.rglob("*")
        if path.is_file()
        and "__pycache__" not in path.parts
        and not path.is_symlink()
    ]
    by_directory = defaultdict(int)
    for path in files:
        relative = path.relative_to(ROOT)
        top = relative.parts[0] if len(relative.parts) > 1 else "root"
        by_directory[top] += path.stat().st_size
    largest = sorted(
        (
            {
                "path": str(path.relative_to(ROOT)),
                "size_bytes": path.stat().st_size,
            }
            for path in files
        ),
        key=lambda row: row["size_bytes"],
        reverse=True,
    )[:40]
    candidates = [
        path
        for path in files
        if path.stat().st_size >= 64 * 1024
        and (
            path.suffix.lower() in {".mp4", ".mcap", ".db3", ".png"}
            or "runs" in path.parts
        )
    ]
    hashes = defaultdict(list)
    for path in candidates:
        hashes[sha256(path)].append(str(path.relative_to(ROOT)))
    duplicate_groups = [
        {"sha256": digest, "paths": paths}
        for digest, paths in hashes.items()
        if len(paths) > 1
    ]
    protected = {}
    for name, path in PROTECTED.items():
        protected[name] = {
            "path": str(path),
            "exists": path.is_file(),
            "sha256": sha256(path) if path.is_file() else None,
        }
    disk = shutil.disk_usage(ROOT)
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-RESOURCE-AUDIT-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": "V015_2_RESOURCE_AUDIT_PASS",
        "root": str(ROOT),
        "disk": {
            "total_bytes": disk.total,
            "used_bytes": disk.used,
            "free_bytes": disk.free,
            "free_percent": disk.free / disk.total * 100.0,
        },
        "project_file_count": len(files),
        "project_size_bytes": sum(path.stat().st_size for path in files),
        "size_by_top_level_directory_bytes": dict(
            sorted(by_directory.items())
        ),
        "largest_files": largest,
        "duplicate_candidate_groups": duplicate_groups,
        "protected_assets": protected,
        "cleanup_policy": {
            "destructive_cleanup_performed": False,
            "reason": (
                "All V015.2 experimental files fit the resource budget and "
                "retain failure or optimization provenance. Frozen V014.2/V015 "
                "assets and historical videos are referenced in place rather "
                "than copied or deleted."
            ),
            "candidates_retained": [
                "videos/V015_2_HEADLESS_CAMERA_LIDAR_FUSION_PRE_ODOM.mp4",
                "videos/V015_2_HEADLESS_CAMERA_LIDAR_FUSION_ZERO_VIEW.mp4",
                "videos/V015_2_RECORDING_PERFORMANCE.mp4",
                "runs/v015_2_dynamic_fusion/session_001",
                "runs/v015_route/failures",
            ],
        },
        "checks": {
            "free_disk_above_50_gib": disk.free >= 50 * 1024**3,
            "no_duplicate_large_artifact_detected": not duplicate_groups,
            "protected_assets_present": all(
                row["exists"] for row in protected.values()
            ),
        },
    }
    if not all(result["checks"].values()):
        result["status"] = "V015_2_RESOURCE_AUDIT_ATTENTION_REQUIRED"
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
