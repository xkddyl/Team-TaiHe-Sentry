#!/usr/bin/env python3
"""Create release asset and GitHub upload manifests."""

from __future__ import annotations

import hashlib
import json
import os
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BACKUPS = Path("/home/xkddyl/RoboMaster/Engineering_Backups")
REPO = "xkddyl/Team-TaiHe-Sentry"
TAG = os.environ.get("SENTRY_RELEASE_TAG", "v015.3-handoff.2")


def sha256(path: Path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    package_manifest = json.loads(
        (ROOT / "REMOTE_ASSET_PACKAGES.json").read_text(encoding="utf-8")
    )
    backup_manifest = json.loads(
        (BACKUPS / "BACKUP_MANIFEST.json").read_text(encoding="utf-8")
    )
    assets = {}
    assets.update(package_manifest["assets"])
    assets["portable"] = backup_manifest["packages"]["portable"]
    assets["acceptance"] = backup_manifest["packages"]["acceptance"]
    runtime_logs = BACKUPS / "SENTRY_V015_3_RUNTIME_LOGS_ARCHIVE.tar.zst"
    assets["runtime_logs"] = {
        "path": str(runtime_logs),
        "size_bytes": runtime_logs.stat().st_size,
        "sha256": sha256(runtime_logs),
    }

    release_rows = {}
    checksum_lines = []
    for key, row in assets.items():
        path = Path(row["path"])
        digest = sha256(path)
        if digest != row["sha256"]:
            raise RuntimeError(f"hash mismatch for {path}")
        upload_name = path.name
        release_rows[key] = {
            "local_path": str(path),
            "name": upload_name,
            "size_bytes": path.stat().st_size,
            "sha256": digest,
            "url": (
                f"https://github.com/{REPO}/releases/download/"
                f"{TAG}/{upload_name}"
            ),
        }
        checksum_lines.append(f"{digest}  {upload_name}")
    sums = ROOT / "REMOTE_RELEASE_SHA256SUMS.txt"
    sums.write_text("\n".join(checksum_lines) + "\n", encoding="utf-8")

    release = {
        "schema": "TAIHE-SENTRY-RELEASE-MANIFEST-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "repository": f"https://github.com/{REPO}",
        "tag": TAG,
        "classification": "DEVELOPMENT_HANDOFF_PRE_RELEASE_PARTIAL_ACCEPTANCE",
        "stable_release": False,
        "assets": release_rows,
        "external_recovery_sources": {
            "robot_private_assets": {
                "url": "https://github.com/xkddyl/sentry-simulation-assets",
                "visibility": "private",
            },
            "official_field": {
                "release": (
                    "https://github.com/hxyulin/rm-map-tools/releases/tag/"
                    "rm2027-assets-20261015"
                ),
                "asset": "rm2027-simulators.zip",
                "size_bytes": 200566425,
            },
        },
        "not_uploaded": package_manifest["not_uploaded"],
    }
    (ROOT / "RELEASE_MANIFEST.json").write_text(
        json.dumps(release, indent=2) + "\n", encoding="utf-8"
    )
    upload = {
        "schema": "TAIHE-SENTRY-GITHUB-UPLOAD-MANIFEST-001",
        "repository": f"https://github.com/{REPO}",
        "target_visibility": "PRIVATE",
        "tag": TAG,
        "release_class": "PRE_RELEASE_PARTIAL_ACCEPTANCE",
        "upload_assets": [
            {
                "name": row["name"],
                "size_bytes": row["size_bytes"],
                "sha256": row["sha256"],
                "source": row["local_path"],
                "reason": "Required for remote recovery or historical evidence",
            }
            for row in release_rows.values()
        ] + [
            {
                "name": sums.name,
                "size_bytes": sums.stat().st_size,
                "sha256": sha256(sums),
                "source": str(sums),
                "reason": "Release-wide SHA-256 verification",
            }
        ],
        "tracked_git_scope": {
            "include": [
                "source", "config", "scenes", "models", "reports",
                "project_memory", "manifests", "docs", "scripts", "tools",
                "tests", "calibration/index files"
            ],
            "exclude": [
                "credentials", "private CAD beyond approved subset",
                "vendor manuals", "arena copies", "large maps",
                "videos", "runtime logs", "rosbags", "build/install",
                "virtual environments", "Codex/chat state"
            ],
        },
    }
    (ROOT / "GITHUB_UPLOAD_MANIFEST.json").write_text(
        json.dumps(upload, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps({
        "status": "RELEASE_MANIFEST_READY",
        "repository": REPO,
        "tag": TAG,
        "assets": len(release_rows) + 1,
        "asset_bytes": (
            sum(row["size_bytes"] for row in release_rows.values())
            + sums.stat().st_size
        ),
    }))


if __name__ == "__main__":
    main()
