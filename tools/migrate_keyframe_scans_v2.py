#!/usr/bin/env python3
"""Migrate trusted legacy object-array keyframe scans to a safe NPZ schema."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("map_directory", type=Path)
    parser.add_argument(
        "--confirm-legacy-pickle",
        action="store_true",
        help="Explicitly accept the trusted legacy object-array file.",
    )
    args = parser.parse_args()
    if not args.confirm_legacy_pickle:
        raise SystemExit(
            "Refusing legacy pickle load without --confirm-legacy-pickle"
        )
    root = args.map_directory.resolve()
    legacy = root / "keyframes/keyframe_scans.npz"
    output = root / "keyframes/keyframe_scans_v2.npz"
    if not legacy.is_file():
        raise SystemExit(f"legacy scan file missing: {legacy}")
    with np.load(legacy, allow_pickle=True) as payload:
        scans = [
            np.asarray(scan, dtype=np.float32).reshape(-1, 3)
            for scan in payload["scans"]
        ]
    points = np.concatenate(scans, axis=0)
    offsets = np.concatenate(
        (
            np.asarray([0], dtype=np.int64),
            np.cumsum([len(scan) for scan in scans], dtype=np.int64),
        )
    )
    staging = root / f".keyframe_scans_v2.staging.{time.time_ns()}.npz"
    np.savez_compressed(staging, points=points, offsets=offsets)
    with np.load(staging, allow_pickle=False) as check:
        if not np.array_equal(check["offsets"], offsets):
            staging.unlink(missing_ok=True)
            raise RuntimeError("migrated scan offsets failed verification")
    os.replace(staging, output)
    manifest_path = root / "map_manifest.json"
    had_manifest = manifest_path.is_file()
    manifest = (
        json.loads(manifest_path.read_text(encoding="utf-8"))
        if had_manifest
        else {
            "schema": "TAIHE-SENTRY-MAP-MANIFEST-001",
            "files": [
                {
                    "path": str(path.relative_to(root)),
                    "size_bytes": path.stat().st_size,
                    "sha256": sha256(path),
                }
                for path in sorted(root.rglob("*"))
                if path.is_file()
                and path
                not in {
                    manifest_path,
                    output,
                }
            ],
        }
    )
    manifest["files"] = [
        row
        for row in manifest.get("files", [])
        if row.get("path") not in {
            "keyframes/keyframe_scans_v2.npz",
            "map_manifest.json",
        }
    ]
    manifest["files"].append(
        {
            "path": "keyframes/keyframe_scans_v2.npz",
            "size_bytes": output.stat().st_size,
            "sha256": sha256(output),
        }
    )
    manifest["migrated_at"] = datetime.now(timezone.utc).isoformat()
    temporary = root / f".map_manifest.staging.{time.time_ns()}"
    temporary.write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )
    os.replace(temporary, manifest_path)
    print(
        json.dumps(
            {
                "status": "KEYFRAME_SCAN_SAFE_MIGRATION_PASS",
                "keyframes": len(scans),
                "points": int(len(points)),
                "output": str(output),
                "sha256": sha256(output),
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
