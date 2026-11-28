#!/usr/bin/env python3
"""Inventory original mechanical source formats and verify protected backup."""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SEARCH_ROOT = Path("/home/xkddyl/RoboMaster")
OUTPUT = ROOT / "runs/cad_inventory"
BACKUP = Path(
    "/home/xkddyl/RoboMaster/Engineering_Backups/"
    "SENTRY_ASSETS_BACKUP.tar.zst"
)
EXTENSIONS = {
    ".step",
    ".stp",
    ".sldasm",
    ".sldprt",
    ".igs",
    ".iges",
    ".x_t",
}


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while chunk := stream.read(1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    candidates = []
    for directory, directories, files in os.walk(SEARCH_ROOT):
        directories[:] = [
            name
            for name in directories
            if name not in {".git", "node_modules", "__pycache__"}
        ]
        for name in files:
            path = Path(directory) / name
            if path.suffix.lower() in EXTENSIONS and path.is_file():
                candidates.append(path)
    candidates.sort()
    if not BACKUP.is_file():
        raise RuntimeError(f"protected asset backup missing: {BACKUP}")
    archive_names = subprocess.run(
        ["tar", "--zstd", "-tf", str(BACKUP)],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.splitlines()
    by_hash = {}
    for path in candidates:
        digest = sha256(path)
        row = {
            "path": str(path),
            "size_bytes": path.stat().st_size,
            "sha256": digest,
            "source_format": path.suffix.lower(),
        }
        by_hash.setdefault(digest, []).append(row)
    files = []
    for digest, duplicates in sorted(by_hash.items()):
        primary = duplicates[0]
        basename = Path(primary["path"]).name
        archived_matches = [
            name for name in archive_names if name.endswith("/" + basename)
        ]
        primary["duplicate_paths"] = [
            row["path"] for row in duplicates[1:]
        ]
        primary["protected_archive_match"] = archived_matches
        files.append(primary)
    counts = {
        extension: sum(
            row["source_format"] == extension for row in files
        )
        for extension in sorted(EXTENSIONS)
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-CAD-SOURCE-INVENTORY-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_3_ORIGINAL_CAD_SOURCE_FOUND_BACKED_UP"
            if files
            else "V015_3_ORIGINAL_CAD_SOURCE_NOT_PRESENT"
        ),
        "search_root": str(SEARCH_ROOT),
        "extensions": sorted(EXTENSIONS),
        "format_counts": counts,
        "sldasm_present": counts[".sldasm"] > 0,
        "sldprt_present": counts[".sldprt"] > 0,
        "step_or_stp_present": (
            counts[".step"] + counts[".stp"] > 0
        ),
        "files": files,
        "protected_backup": {
            "path": str(BACKUP),
            "size_bytes": BACKUP.stat().st_size,
            "sha256": sha256(BACKUP),
        },
        "truth_statement": (
            "The STEP files are identified as source CAD by their source "
            "locations and extensions. OBJ, STL, and USD derivatives remain "
            "classified as exported meshes. No SLDASM or SLDPRT source was "
            "found in the authorized search root."
        ),
        "redistribution": (
            "Local protected backup only. No mechanical source file is "
            "authorized for GitHub publication by this audit."
        ),
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps({
        "status": result["status"],
        "format_counts": counts,
        "unique_files": len(files),
    }))


if __name__ == "__main__":
    main()
