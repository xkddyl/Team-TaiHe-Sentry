#!/usr/bin/env python3
"""Seal final artifact hashes and synchronize the morning acceptance index."""

from __future__ import annotations

import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
INDEX = ROOT.parent / "NIGHT_ACCEPTANCE_V015_2"
BACKUPS = Path("/home/xkddyl/RoboMaster/Engineering_Backups")


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    backup = json.loads(
        (BACKUPS / "BACKUP_MANIFEST.json").read_text(encoding="utf-8")
    )
    backup_lines = [
        "# V015.2 Backup Index",
        "",
        f"Manifest: `{BACKUPS / 'BACKUP_MANIFEST.json'}`",
        "",
    ]
    for name, row in backup["packages"].items():
        backup_lines.append(
            f"- {name}: `{row['path']}`; {row['size_bytes']} bytes; "
            f"SHA-256 `{row['sha256']}`"
        )
    backup_lines.extend(
        [
            "- V015.1 runtime logs: "
            f"`{BACKUPS / 'SENTRY_V015_1_RUNTIME_LOGS_ARCHIVE.tar.zst'}`",
            "- V015.2 runtime logs: "
            f"`{BACKUPS / 'SENTRY_V015_2_RUNTIME_LOGS_ARCHIVE.tar.zst'}`",
            "- All local packages are on the same physical disk.",
        ]
    )
    backup_text = "\n".join(backup_lines) + "\n"
    (ROOT / "docs/history/root_handoff/BACKUP_INDEX.md").write_text(backup_text, encoding="utf-8")
    (INDEX / "BACKUP_INDEX.md").write_text(backup_text, encoding="utf-8")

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
        ROOT / "docs/history/root_handoff/BACKUP_INDEX.md",
        ROOT / "runs/final/RESULT.json",
        ROOT / "runs/final/SNAPSHOT.json",
    ):
        if path.is_file():
            artifact_paths.append(path)
    records = []
    for path in sorted(set(artifact_paths)):
        resolved = path.resolve()
        records.append(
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
        "sealed_at": datetime.now(timezone.utc).isoformat(),
        "artifact_count": len(records),
        "artifacts": records,
    }
    (ROOT / "ARTIFACT_MANIFEST.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )
    checksum_paths = [
        ROOT / "docs/history/root_handoff/STATUS.json",
        ROOT / "docs/history/root_handoff/TEST_MATRIX.json",
        ROOT / "docs/history/root_handoff/HANDOFF.md",
        ROOT / "docs/history/root_handoff/BLOCKERS.md",
        ROOT / "README.md",
        ROOT / "ARTIFACT_MANIFEST.json",
        ROOT / "docs/history/root_handoff/BACKUP_INDEX.md",
        ROOT / "runs/final/RESULT.json",
        ROOT / "runs/final/SNAPSHOT.json",
    ]
    checksum_paths.extend((ROOT / "reports").glob("V015_2_*.md"))
    checksum_paths.extend((ROOT / "reports").glob("V015_2_*.pdf"))
    checksum_paths.extend((ROOT / "videos").glob("V015_2*.mp4"))
    checksum_text = "\n".join(
        f"{sha256(path.resolve())}  {path.relative_to(ROOT)}"
        for path in sorted(set(checksum_paths))
    ) + "\n"
    (ROOT / "SHA256SUMS").write_text(checksum_text, encoding="utf-8")

    index_checksum_paths = []
    for name in (
        "STATUS.json",
        "TEST_MATRIX.json",
        "PROGRESS.json",
        "GITHUB_RELEASE_STATUS.json",
        "REPORT_INDEX.md",
        "VIDEO_INDEX.md",
        "MAP_INDEX.md",
        "BACKUP_INDEX.md",
        "START_COMMANDS.md",
        "BLOCKERS.md",
        "MORNING_ACCEPTANCE.md",
    ):
        path = INDEX / name
        if not path.is_file():
            source = ROOT / name
            if not source.exists():
                migration = json.loads((ROOT / "manifests/FINAL_PATH_MIGRATION.json").read_text())
                source = ROOT / next((r["new"] for r in migration["migrations"] if r["old"] == name), name)
            if source.is_file():
                path.write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
        if path.is_file():
            index_checksum_paths.append(path)
    (INDEX / "SHA256SUMS").write_text(
        "\n".join(
            f"{sha256(path)}  {path.name}" for path in index_checksum_paths
        )
        + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "status": "V015_2_DELIVERY_SEALED",
                "artifact_count": len(records),
                "sha256_entries": len(checksum_paths),
                "index": str(INDEX),
            }
        )
    )


if __name__ == "__main__":
    main()
