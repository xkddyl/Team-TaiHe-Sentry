#!/usr/bin/env python3
"""Audit active runtime files for original-host absolute dependencies."""

from __future__ import annotations

import argparse
import json
import os
import re
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
OLD_PREFIXES = (
    "/home/" + "xkddyl/RoboMaster/",
    "/home/" + "xkddyl/RmNature/",
)


def active_files(root: Path):
    files = []
    for relative in (
        "BOOTSTRAP.sh",
        "RESTORE_PROJECT.sh",
        "SETUP_ENVIRONMENT.sh",
        "CHECK_ENVIRONMENT.sh",
        "CHECK_PROJECT_STATE.sh",
        "START_V015_3_HEADLESS_MAPPING.sh",
        "START_V015_3_HEADLESS_FUSION.sh",
        "STOP_V015_3_ALL.sh",
        "CHECK_V015_3_STATUS.sh",
    ):
        files.append(root / relative)
    for directory in (
        "config",
        "scenes",
        "ros2_ws/src",
        "scripts",
    ):
        files.extend((root / directory).rglob("*"))
    for name in (
        "tools/launch_headless.sh",
        "tools/launch_gui.sh",
        "tools/v014_motion_runtime.py",
        "tools/v014_watch.py",
        "tools/v014_runtime.py",
        "tools/open_v015_2_headless_scene.py",
        "tools/v015_3_common.sh",
        "tools/v015_3_manager.sh",
        "tools/project_paths.py",
        "tools/capture_fusion_snapshot.py",
        "tools/run_v015_2_full_mapping.py",
        "tools/run_v015_mapping_route.py",
        "tools/run_v015_2_motion_soak.py",
    ):
        files.append(root / name)
    return sorted(
        path
        for path in set(files)
        if path.is_file()
        and path.suffix.lower()
        in {".py", ".sh", ".json", ".yaml", ".yml", ".usda", ".urdf"}
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    root = args.root.resolve()
    self_path = Path(__file__).resolve()
    findings = []
    for path in active_files(root):
        if path.resolve() == self_path:
            continue
        if path.name.endswith((".local.yaml", ".local.yml")):
            continue
        try:
            lines = path.read_text(encoding="utf-8").splitlines()
        except (OSError, UnicodeDecodeError):
            continue
        for number, line in enumerate(lines, 1):
            if any(prefix in line for prefix in OLD_PREFIXES):
                findings.append(
                    {
                        "path": str(path.relative_to(root)),
                        "line": number,
                        "text": line.strip()[:500],
                    }
                )
    result = {
        "schema": "TAIHE-SENTRY-PORTABLE-PATH-AUDIT-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "project_root": str(root),
        "status": "PASS" if not findings else "FAIL",
        "finding_count": len(findings),
        "findings": findings,
        "scope": (
            "Active runtime/config/scene/script files only. Historical reports "
            "may retain original absolute paths as provenance."
        ),
    }
    output = args.output or root / "manifests/PATH_RELOCATION_AUDIT.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result))
    raise SystemExit(0 if not findings else 1)


if __name__ == "__main__":
    main()
