#!/usr/bin/env python3
"""Audit generated storage and produce a protected cleanup plan."""

from __future__ import annotations

import csv
import hashlib
import json
import os
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT.parent
MAINTENANCE = ROOT / "maintenance"
PROTECTED_ROOTS = {
    ROOT.parent / "S-ROS-FUSION-01",
    ROOT.parent / "S-ROS-FUSION-01-V014",
    ROOT.parent / "S-ROS-FUSION-01-V014-1",
    ROOT.parent / "S-ROS-FUSION-01-V014-2",
    ROOT.parent / "S-ROS-FUSION-01-V014-3V3",
    ROOT.parent / "S-ROS-FUSION-01-V015",
    ROOT.parent / "S-ROS-FUSION-01-V015-1",
}


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    MAINTENANCE.mkdir(parents=True, exist_ok=True)
    files = []
    symlinks = []
    for path in GENERATED.rglob("*"):
        try:
            stat = path.lstat()
        except FileNotFoundError:
            continue
        if path.is_symlink():
            symlinks.append(
                {
                    "path": str(path),
                    "target": os.readlink(path),
                    "inside_generated": str(path.resolve()).startswith(
                        str(GENERATED)
                    ),
                }
            )
            continue
        if not path.is_file():
            continue
        files.append(
            {
                "path": str(path),
                "relative": str(path.relative_to(GENERATED)),
                "size_bytes": stat.st_size,
                "inode": stat.st_ino,
                "link_count": stat.st_nlink,
                "mtime": stat.st_mtime,
            }
        )
    total = sum(row["size_bytes"] for row in files)
    by_project = defaultdict(int)
    for row in files:
        parts = Path(row["relative"]).parts
        by_project[parts[0] if parts else "."] += row["size_bytes"]
    inventory = {
        "schema": "S-ROS-FUSION-01-V015-3-RESOURCE-INVENTORY-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "generated_root": str(GENERATED),
        "file_count": len(files),
        "symlink_count": len(symlinks),
        "total_bytes": total,
        "size_by_project": dict(sorted(by_project.items())),
        "protected_roots": [str(path) for path in sorted(PROTECTED_ROOTS)],
    }
    (MAINTENANCE / "RESOURCE_INVENTORY.json").write_text(
        json.dumps(inventory, indent=2) + "\n", encoding="utf-8"
    )
    largest = sorted(files, key=lambda row: row["size_bytes"], reverse=True)[
        :500
    ]
    with (MAINTENANCE / "LARGE_FILES.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=(
                "path",
                "relative",
                "size_bytes",
                "inode",
                "link_count",
                "mtime",
            ),
        )
        writer.writeheader()
        writer.writerows(largest)
    candidates = [
        row
        for row in files
        if row["size_bytes"] >= 1024 * 1024
        and Path(row["path"]).suffix.lower()
        in {".mp4", ".mcap", ".db3", ".log", ".png", ".bag"}
    ]
    by_size = defaultdict(list)
    for row in candidates:
        by_size[row["size_bytes"]].append(row)
    duplicate_rows = []
    for size, group in by_size.items():
        if len(group) < 2:
            continue
        by_hash = defaultdict(list)
        for row in group:
            by_hash[sha256(Path(row["path"]))].append(row)
        for digest, entries in by_hash.items():
            if len(entries) > 1:
                for row in entries:
                    duplicate_rows.append(
                        {
                            "sha256": digest,
                            "size_bytes": size,
                            "path": row["path"],
                        }
                    )
    with (MAINTENANCE / "DUPLICATE_FILES.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(
            stream, fieldnames=("sha256", "size_bytes", "path")
        )
        writer.writeheader()
        writer.writerows(duplicate_rows)
    v0151 = ROOT.parent / "S-ROS-FUSION-01-V015-1"
    archive_candidates = []
    for relative in ("headless_runs", "gui_runs"):
        path = v0151 / relative
        size = sum(
            item.stat().st_size
            for item in path.rglob("*")
            if item.is_file() and not item.is_symlink()
        )
        if path.is_dir() and size > 0:
            archive_candidates.append(
                {
                    "path": str(path),
                    "size_bytes": size,
                    "action": "ARCHIVE_THEN_REMOVE",
                    "reason": (
                        "Historical raw Kit startup/console logs; official "
                        "machine-readable receipts are under runs/ and reports."
                    ),
                }
            )
    current_cache = []
    for path in ROOT.rglob("*"):
        if (
            path.is_file()
            and (
                "__pycache__" in path.parts
                or path.suffix == ".pyc"
                or path.stat().st_size == 0
            )
        ):
            current_cache.append(
                {
                    "path": str(path),
                    "size_bytes": path.stat().st_size,
                    "action": "REMOVE",
                    "reason": "Regenerable cache or zero-byte temporary file.",
                }
            )
    plan = {
        "schema": "S-ROS-FUSION-01-V015-3-CLEANUP-PLAN-001",
        "default_mode": "DRY_RUN",
        "archive_candidates": archive_candidates,
        "current_project_cache_candidates": current_cache,
        "protected": [
            "original robot source assets",
            "RMUL2027 arena source",
            "OpenCalib source",
            "all frozen project trees",
            "formal reports",
            "formal maps",
            "formal videos",
            "uniquely valuable failed-run evidence",
        ],
    }
    (MAINTENANCE / "CLEANUP_PLAN.json").write_text(
        json.dumps(plan, indent=2) + "\n", encoding="utf-8"
    )
    print(
        json.dumps(
            {
                "inventory": str(MAINTENANCE / "RESOURCE_INVENTORY.json"),
                "file_count": len(files),
                "total_bytes": total,
                "archive_candidates": archive_candidates,
                "duplicate_files": len(duplicate_rows),
            }
        )
    )


if __name__ == "__main__":
    main()
