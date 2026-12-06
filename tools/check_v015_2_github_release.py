#!/usr/bin/env python3
"""Build the local GitHub release decision and upload manifest."""

from __future__ import annotations

import hashlib
import json
import re
import subprocess
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SECRET_PATTERNS = {
    "github_token": re.compile(r"(?:ghp_|github_pat_)[A-Za-z0-9_]{20,}"),
    "aws_access_key": re.compile(r"AKIA[0-9A-Z]{16}"),
    "private_key": re.compile(
        r"-----BEGIN (?:RSA|OPENSSH|EC) PRIVATE KEY-----"
    ),
}


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def git(*args):
    return subprocess.run(
        ["git", *args],
        cwd=ROOT,
        text=True,
        capture_output=True,
        check=False,
    )


def main():
    status = json.loads(
        (ROOT / "docs/history/root_handoff/STATUS.json").read_text(encoding="utf-8")
    )
    remotes = git("remote", "-v").stdout.strip()
    tracked = git("ls-files").stdout.splitlines()
    files = []
    secrets = []
    large = []
    for relative in tracked:
        if relative in {
            "GITHUB_UPLOAD_MANIFEST.json",
            "GITHUB_RELEASE_STATUS.json",
        }:
            continue
        path = ROOT / relative
        if not path.is_file():
            continue
        size = path.stat().st_size
        record = {
            "path": relative,
            "size_bytes": size,
            "sha256": sha256(path),
        }
        files.append(record)
        if size > 50 * 1024 * 1024:
            large.append(record)
        try:
            text = path.read_text(encoding="utf-8")
        except (UnicodeDecodeError, OSError):
            continue
        for name, pattern in SECRET_PATTERNS.items():
            if pattern.search(text):
                secrets.append({"path": relative, "pattern": name})
    release_eligible = bool(status.get("official_release_eligible"))
    if not remotes:
        release_status = "GITHUB_REMOTE_REQUIRED"
    elif secrets or large:
        release_status = "GITHUB_UPLOAD_BLOCKED_BY_SCAN"
    elif not release_eligible:
        release_status = "RELEASE_GATES_INCOMPLETE"
    else:
        release_status = "READY_FOR_AUTHORIZED_PUSH"
    manifest = {
        "schema": "S-ROS-FUSION-01-V015-3-GITHUB-UPLOAD-MANIFEST-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "status": release_status,
        "files": files,
        "file_count": len(files),
        "large_files_over_50mib": large,
        "secret_findings": secrets,
        "excluded_classes": [
            "private CAD and hardware documents",
            "third-party arena/OpenCalib assets without explicit rights",
            "maps, videos, rosbags and sensor datasets",
            "build/install/log directories, caches and virtual environments",
            "credentials, tokens, private keys and .env files",
        ],
    }
    (ROOT / "GITHUB_UPLOAD_MANIFEST.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )
    release = {
        "schema": "S-ROS-FUSION-01-V015-3-GITHUB-RELEASE-STATUS-002",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "status": release_status,
        "remote": remotes or None,
        "official_release_eligible": release_eligible,
        "tag": None,
        "push_performed": False,
        "force_push_performed": False,
        "reason": (
            "No authorized remote is configured."
            if not remotes
            else (
                "Upload scan or release gates prevent publication."
                if not release_eligible or secrets or large
                else "Authorized release checks passed."
            )
        ),
    }
    (ROOT / "docs/history/root_handoff/GITHUB_RELEASE_STATUS.json").write_text(
        json.dumps(release, indent=2) + "\n", encoding="utf-8"
    )
    (ROOT.parent / "NIGHT_ACCEPTANCE_V015_2/GITHUB_RELEASE_STATUS.json").write_text(
        json.dumps(release, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(release))
    if release_status != "READY_FOR_AUTHORIZED_PUSH":
        raise SystemExit(2)


if __name__ == "__main__":
    main()
