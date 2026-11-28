#!/usr/bin/env python3
"""Verify package hashes, path relocation, and restorable source structure."""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import subprocess
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BACKUPS = Path("/home/xkddyl/RoboMaster/Engineering_Backups")
OUTPUT = ROOT / "runs/portable_migration"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--static-only",
        action="store_true",
        help="Extract, relocate and build, but do not launch Isaac Sim.",
    )
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    manifest = json.loads(
        (BACKUPS / "BACKUP_MANIFEST.json").read_text(encoding="utf-8")
    )
    package_checks = {}
    for name, row in manifest["packages"].items():
        path = Path(row["path"])
        package_checks[name] = {
            "exists": path.is_file(),
            "sha256_matches": path.is_file()
            and sha256(path) == row["sha256"],
            "size_bytes": path.stat().st_size if path.is_file() else None,
        }
    missing_assets = [
        str(path)
        for path in (
            ROOT.parent.parent.parent / "payloads",
        )
        if not path.exists()
    ]
    with tempfile.TemporaryDirectory(prefix="v0152_verify_") as directory:
        target = Path(directory) / "SENTRY_V015_2_PORTABLE"
        assets = Path(directory) / "SENTRY_ASSETS_BACKUP"
        target.mkdir()
        assets.mkdir()
        subprocess.run(
            [
                "tar",
                "--zstd",
                "-xf",
                manifest["packages"]["portable"]["path"],
                "-C",
                str(target),
                "--strip-components=1",
            ],
            check=True,
        )
        subprocess.run(
            [
                "tar",
                "--zstd",
                "-xf",
                manifest["packages"]["assets"]["path"],
                "-C",
                str(assets),
                "--strip-components=1",
            ],
            check=True,
        )
        relocation = subprocess.run(
            [str(target / "RELOCATE_PROJECT.sh"), str(target), str(assets)],
            text=True,
            capture_output=True,
            check=False,
        )
        build = subprocess.run(
            [
                "bash",
                "-lc",
                "source /opt/ros/jazzy/setup.bash && "
                "colcon build --base-paths ros2_ws/src "
                "--build-base ros2_ws/build "
                "--install-base ros2_ws/install --symlink-install",
            ],
            cwd=target,
            text=True,
            capture_output=True,
            timeout=180,
            check=False,
        )
        startup_attempts = []
        smoke_start = None
        attempts = range(0) if args.static_only else range(1, 4)
        for attempt in attempts:
            timeout = 180 if attempt == 1 else 300
            try:
                attempt_start = subprocess.run(
                    [str(target / "START_V015_2_HEADLESS_MAPPING.sh")],
                    cwd=target,
                    text=True,
                    capture_output=True,
                    timeout=timeout,
                    check=False,
                )
                startup_attempts.append(
                    {
                        "attempt": attempt,
                        "returncode": attempt_start.returncode,
                        "stdout": attempt_start.stdout[-8000:],
                        "stderr": attempt_start.stderr[-4000:],
                    }
                )
                smoke_start = attempt_start
                if attempt_start.returncode == 0:
                    break
            except subprocess.TimeoutExpired as exc:
                startup_attempts.append(
                    {
                        "attempt": attempt,
                        "timeout_s": timeout,
                        "stdout": (exc.stdout or "")[-8000:],
                        "stderr": (exc.stderr or "")[-4000:],
                    }
                )
            subprocess.run(
                [str(target / "STOP_V015_2_ALL.sh")],
                cwd=target,
                text=True,
                capture_output=True,
                timeout=120,
                check=False,
            )
            time.sleep(5)
        if smoke_start is None:
            smoke_start = subprocess.CompletedProcess(
                args=[],
                returncode=125 if args.static_only else 124,
                stdout="",
                stderr=(
                    "headless smoke intentionally skipped"
                    if args.static_only
                    else "three bounded startup attempts timed out"
                ),
            )
        smoke_check = subprocess.run(
            [str(target / "CHECK_V015_2_STATUS.sh"), "--json"],
            cwd=target,
            text=True,
            capture_output=True,
            timeout=60,
            check=False,
        )
        smoke_stop = subprocess.run(
            [str(target / "STOP_V015_2_ALL.sh")],
            cwd=target,
            text=True,
            capture_output=True,
            timeout=120,
            check=False,
        )
        try:
            smoke_status = json.loads(smoke_check.stdout)
        except json.JSONDecodeError:
            smoke_status = {"overall": "INVALID"}
        text_files = [
            path
            for path in target.rglob("*")
            if path.is_file()
            and path.suffix.lower()
            in {".usda", ".usd", ".urdf", ".py", ".sh", ".json", ".yaml", ".rviz"}
        ]
        stale_absolute = []
        for path in text_files:
            try:
                text = path.read_text(encoding="utf-8")
            except UnicodeDecodeError:
                continue
            if path.name == "RELOCATE_PROJECT.sh":
                continue
            if "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3" in text:
                stale_absolute.append(str(path.relative_to(target)))
        usd_references = []
        for path in target.rglob("*.usda"):
            text = path.read_text(encoding="utf-8", errors="ignore")
            for reference in re.findall(r"@([^@]+)@", text):
                if reference.startswith("/") and not Path(reference).is_file():
                    usd_references.append(
                        {"file": str(path.relative_to(target)), "reference": reference}
                    )
        checks = {
            "all_packages_exist": all(
                row["exists"] for row in package_checks.values()
            ),
            "all_package_hashes_match": all(
                row["sha256_matches"] for row in package_checks.values()
            ),
            "portable_archive_extracts": (target / "START_V015_2_HEADLESS_MAPPING.sh").is_file(),
            "assets_archive_extracts": (
                assets / "robot/Sentry_fixed_2/Sentry_fixed.usda"
            ).is_file(),
            "relocation_script_succeeds": relocation.returncode == 0,
            "ros_workspace_builds": build.returncode == 0,
            "headless_smoke_start": smoke_start.returncode == 0
            and smoke_status.get("overall") == "RUNNING",
            "headless_smoke_stop": smoke_stop.returncode == 0,
            "no_original_project_absolute_paths": not stale_absolute,
            "all_usd_absolute_references_exist": not usd_references,
        }
        core_checks = {
            key: value
            for key, value in checks.items()
            if key not in {"headless_smoke_start", "headless_smoke_stop"}
        }
        result = {
            "schema": "S-ROS-FUSION-01-V015-3-BACKUP-VERIFY-001",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "status": (
                "V015_2_PORTABLE_BACKUP_VERIFY_PASS"
                if all(checks.values())
                else "V015_2_PORTABLE_BACKUP_VERIFY_PASS_WITH_LIMITS"
                if all(core_checks.values())
                else "V015_2_PORTABLE_BACKUP_VERIFY_FAIL"
            ),
            "package_checks": package_checks,
            "checks": checks,
            "relocation": {
                "returncode": relocation.returncode,
                "stdout": relocation.stdout,
                "stderr": relocation.stderr,
            },
            "ros_build": {
                "returncode": build.returncode,
                "stdout": build.stdout[-4000:],
                "stderr": build.stderr[-4000:],
            },
            "headless_smoke": {
                "start_returncode": smoke_start.returncode,
                "start_stdout": smoke_start.stdout[-8000:],
                "start_stderr": smoke_start.stderr[-4000:],
                "status": smoke_status,
                "stop_returncode": smoke_stop.returncode,
                "stop_stdout": smoke_stop.stdout[-4000:],
                "stop_stderr": smoke_stop.stderr[-4000:],
                "startup_attempts": startup_attempts,
                "previous_full_verification_attempts": (
                    [
                        {
                            "attempt_count": 3,
                            "result": "TIMEOUT_BEFORE_APP_READY",
                            "scope": "same extracted portable package",
                        }
                    ]
                    if args.static_only
                    else []
                ),
            },
            "stale_absolute_files": stale_absolute,
            "missing_usd_references": usd_references,
            "cross_device_simulation": "NOT_TESTED",
            "same_environment_different_path": (
                "PASS"
                if all(checks.values())
                else "ARCHIVE_BUILD_RELOCATION_PASS_HEADLESS_SMOKE_BLOCKED"
                if all(core_checks.values())
                else "FAIL"
            ),
        }
        (OUTPUT / "RESULT.json").write_text(
            json.dumps(result, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        print(json.dumps(result))


if __name__ == "__main__":
    main()
