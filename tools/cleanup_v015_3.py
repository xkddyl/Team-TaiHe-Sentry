#!/usr/bin/env python3
"""Bounded V015.3-only archive and cache cleanup."""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import subprocess
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BACKUPS = Path("/home/xkddyl/RoboMaster/Engineering_Backups")
MAINTENANCE = ROOT / "maintenance"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def size(path):
    path = Path(path)
    if not path.exists():
        return 0
    if path.is_file():
        return path.stat().st_size
    return sum(
        item.stat().st_size
        for item in path.rglob("*")
        if item.is_file() and not item.is_symlink()
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--apply", action="store_true")
    args = parser.parse_args()
    MAINTENANCE.mkdir(parents=True, exist_ok=True)
    BACKUPS.mkdir(parents=True, exist_ok=True)
    before_project = size(ROOT)
    before_disk = shutil.disk_usage(ROOT).free
    headless = ROOT / "headless_runs"
    cache_directories = sorted(
        path
        for path in ROOT.rglob("__pycache__")
        if path.is_dir()
    )
    zero_files = sorted(
        path
        for path in ROOT.rglob("*")
        if path.is_file()
        and path.stat().st_size == 0
        and (
            path.suffix in {".log", ".stdout", ".stderr"}
            or path.name == "COLCON_IGNORE"
        )
    )
    plan = {
        "schema": "S-ROS-FUSION-01-V015-3-CLEANUP-PLAN-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "mode": "APPLY" if args.apply else "DRY_RUN",
        "headless_runs": {
            "path": str(headless),
            "size_bytes": size(headless),
            "action": "ARCHIVE_AND_REMOVE",
        },
        "cache_directories": [
            {
                "path": str(path),
                "size_bytes": size(path),
                "action": "REMOVE_REGENERABLE",
            }
            for path in cache_directories
        ],
        "zero_byte_files": [
            {
                "path": str(path),
                "size_bytes": 0,
                "action": "REMOVE_ZERO_BYTE_TEMP",
            }
            for path in zero_files
        ],
    }
    (MAINTENANCE / "CLEANUP_PLAN.json").write_text(
        json.dumps(plan, indent=2) + "\n", encoding="utf-8"
    )
    if not args.apply:
        print(json.dumps({
            "mode": "DRY_RUN",
            "headless_bytes": plan["headless_runs"]["size_bytes"],
            "cache_directories": len(cache_directories),
            "zero_files": len(zero_files),
        }))
        return
    archive = BACKUPS / "SENTRY_V015_3_RUNTIME_LOGS_ARCHIVE.tar.zst"
    archive_receipt = None
    if headless.is_dir() and any(headless.iterdir()):
        subprocess.run(
            [
                "tar",
                "--zstd",
                "-cf",
                str(archive),
                "-C",
                str(ROOT),
                "headless_runs",
            ],
            check=True,
        )
        listing = subprocess.run(
            ["tar", "--zstd", "-tf", str(archive)],
            check=True,
            capture_output=True,
            text=True,
        )
        if "headless_runs/" not in listing.stdout:
            raise RuntimeError("runtime log archive verification failed")
        archive_receipt = {
            "path": str(archive),
            "size_bytes": archive.stat().st_size,
            "sha256": sha256(archive),
            "verified_listing": True,
        }
        shutil.rmtree(headless)
    deleted = []
    for path in cache_directories:
        if path.exists():
            deleted.append(
                {
                    "path": str(path),
                    "size_bytes": size(path),
                    "action": "REMOVE_REGENERABLE_CACHE",
                }
            )
            shutil.rmtree(path)
    for path in zero_files:
        if path.exists():
            path.unlink()
            deleted.append(
                {
                    "path": str(path),
                    "size_bytes": 0,
                    "action": "REMOVE_ZERO_BYTE_TEMP",
                }
            )
    after_project = size(ROOT)
    after_disk = shutil.disk_usage(ROOT).free
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-CLEANUP-RECEIPT-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "archive": archive_receipt,
        "deleted": deleted,
        "headless_runs_removed_after_verified_archive": (
            archive_receipt is not None and not headless.exists()
        ),
        "project_bytes_before": before_project,
        "project_bytes_after": after_project,
        "project_bytes_reduced": before_project - after_project,
        "disk_available_before_bytes": before_disk,
        "disk_available_after_bytes": after_disk,
        "disk_available_net_change_bytes": after_disk - before_disk,
        "protected_roots_untouched": [
            str(ROOT.parent / "S-ROS-FUSION-01-V015-2"),
            str(ROOT / "maps"),
            str(ROOT / "reports"),
            str(ROOT / "runs"),
            str(ROOT / "videos"),
        ],
    }
    (MAINTENANCE / "DELETED_FILES.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    (MAINTENANCE / "RETAINED_FILES.json").write_text(
        json.dumps(
            {
                "schema": "S-ROS-FUSION-01-V015-3-RETAINED-FILES-001",
                "retained_roots": result["protected_roots_untouched"]
                + [
                    str(BACKUPS / "SENTRY_ASSETS_BACKUP.tar.zst"),
                    str(archive),
                ],
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    (MAINTENANCE / "RESOURCE_BEFORE_AFTER.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps({
        "status": "V015_3_BOUNDED_CLEANUP_APPLIED",
        "project_bytes_reduced": before_project - after_project,
        "archive": archive_receipt,
    }))


if __name__ == "__main__":
    main()
