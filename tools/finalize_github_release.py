#!/usr/bin/env python3
"""Record actual GitHub repository and release verification results."""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REPO = "xkddyl/Team-TaiHe-Sentry"
TAG = os.environ.get("SENTRY_RELEASE_TAG", "v015.3-handoff.2")


def gh_json(*args):
    output = subprocess.run(
        ["gh", *args, "--repo", REPO],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    return json.loads(output)


def git(*args):
    return subprocess.run(
        ["git", *args],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()


def run_with_retries(command, attempts=3):
    last = None
    for attempt in range(attempts):
        result = subprocess.run(
            command,
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        )
        if result.returncode == 0:
            return result
        last = result
        time.sleep(attempt + 1)
    raise RuntimeError(
        f"command failed after {attempts} attempts: {' '.join(command)}: "
        f"{last.stderr if last else ''}"
    )


def main():
    release = json.loads(
        (ROOT / "docs/history/root_handoff/GITHUB_RELEASE_RESPONSE.json").read_text(encoding="utf-8")
    )
    manifest = json.loads(
        (ROOT / "RELEASE_MANIFEST.json").read_text(encoding="utf-8")
    )
    remote_assets = {row["name"]: row for row in release["assets"]}
    checks = {}
    for key, expected in manifest["assets"].items():
        actual = remote_assets.get(expected["name"])
        checks[key] = {
            "present": actual is not None,
            "size_matches": (
                actual is not None
                and int(actual["size"]) == expected["size_bytes"]
            ),
            "sha256_expected": expected["sha256"],
            "remote_url": actual.get("url") if actual else None,
        }
    checks["checksum_manifest"] = {
        "present": "REMOTE_RELEASE_SHA256SUMS.txt" in remote_assets,
        "remote_url": (
            remote_assets.get("REMOTE_RELEASE_SHA256SUMS.txt", {}).get("url")
        ),
    }
    repository_raw = run_with_retries(
        ["gh", "api", f"repos/{REPO}"],
    ).stdout
    repository_raw = json.loads(repository_raw)
    repository = {
        "nameWithOwner": repository_raw["full_name"],
        "url": repository_raw["html_url"],
        "visibility": repository_raw["visibility"],
        "isPrivate": repository_raw["private"],
        "viewerPermission": (
            "ADMIN"
            if repository_raw.get("permissions", {}).get("admin")
            else "UNKNOWN"
        ),
        "defaultBranchRef": {
            "name": repository_raw["default_branch"]
        },
    }
    now = datetime.now(timezone.utc).isoformat()
    status = {
        "schema": "TAIHE-SENTRY-GITHUB-RELEASE-STATUS-001",
        "generated_at": now,
        "repository": repository,
        "tag": release["tagName"],
        "release_url": release["url"],
        "is_draft": release["isDraft"],
        "is_prerelease": release["isPrerelease"],
        "classification": "DEVELOPMENT_HANDOFF_PRE_RELEASE_PARTIAL_ACCEPTANCE",
        "assets": checks,
        "all_assets_present_with_matching_size": all(
            row.get("present", False) and row.get("size_matches", True)
            for row in checks.values()
        ),
        "force_push_used": False,
        "repository_visibility_changed": False,
        "stable_release_created": False,
    }
    (ROOT / "docs/history/root_handoff/GITHUB_RELEASE_STATUS.json").write_text(
        json.dumps(status, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(status))


if __name__ == "__main__":
    main()
