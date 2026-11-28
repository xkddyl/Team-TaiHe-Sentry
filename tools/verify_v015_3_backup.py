#!/usr/bin/env python3
"""Extract V015.3 backups at a new path, relocate, build and smoke test."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import signal
import subprocess
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BACKUPS = Path("/home/xkddyl/RoboMaster/Engineering_Backups")
OUTPUT = ROOT / "runs/portable_migration"


def sha256(path: Path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def run(command, cwd=None, timeout=300):
    return subprocess.run(
        command,
        cwd=cwd,
        text=True,
        capture_output=True,
        timeout=timeout,
        check=False,
    )


def cleanup_owned_processes(root: Path):
    root = root.resolve()
    selected = []
    for process in Path("/proc").iterdir():
        if not process.name.isdigit():
            continue
        try:
            cwd = os.readlink(process / "cwd").removesuffix(" (deleted)")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if cwd == str(root):
            selected.append(int(process.name))
    for pid in selected:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        if not any(Path(f"/proc/{pid}").exists() for pid in selected):
            return selected
        time.sleep(0.2)
    for pid in selected:
        if Path(f"/proc/{pid}").exists():
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    return selected


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--static-only", action="store_true")
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    manifest_path = BACKUPS / "BACKUP_MANIFEST.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    packages = manifest["packages"]
    package_checks = {
        name: {
            "path": row["path"],
            "exists": Path(row["path"]).is_file(),
            "sha256_matches": (
                Path(row["path"]).is_file()
                and sha256(Path(row["path"])) == row["sha256"]
            ),
            "size_bytes": (
                Path(row["path"]).stat().st_size
                if Path(row["path"]).is_file()
                else None
            ),
        }
        for name, row in packages.items()
    }
    with tempfile.TemporaryDirectory(prefix="v0153_relocated_") as directory:
        staging = Path(directory)
        target = staging / "different_path" / "SENTRY_V015_3_PORTABLE"
        assets = staging / "different_asset_path" / "SENTRY_ASSETS_BACKUP"
        target.mkdir(parents=True)
        assets.mkdir(parents=True)
        extract_portable = run(
            [
                "tar",
                "--zstd",
                "-xf",
                packages["portable"]["path"],
                "-C",
                str(target),
                "--strip-components=1",
            ],
            timeout=300,
        )
        extract_assets = run(
            [
                "tar",
                "--zstd",
                "-xf",
                packages["assets"]["path"],
                "-C",
                str(assets),
                "--strip-components=1",
            ],
            timeout=600,
        )
        relocate = run(
            [
                str(target / "RELOCATE_PROJECT.sh"),
                str(target),
                str(assets),
            ],
            cwd=target,
            timeout=180,
        )
        build = run(
            [
                "bash",
                "-lc",
                "source /opt/ros/jazzy/setup.bash && "
                "colcon build --base-paths ros2_ws/src "
                "--build-base ros2_ws/build "
                "--install-base ros2_ws/install --symlink-install",
            ],
            cwd=target,
            timeout=300,
        )
        stale_absolute = []
        for path in target.rglob("*"):
            if (
                not path.is_file()
                or path.suffix.lower()
                not in {
                    ".py",
                    ".sh",
                    ".json",
                    ".yaml",
                    ".yml",
                    ".usda",
                    ".usd",
                    ".urdf",
                }
            ):
                continue
            try:
                text = path.read_text(encoding="utf-8")
            except UnicodeDecodeError:
                continue
            if (
                "/S-ROS-FUSION-01-V015-3" in text
                and path.name not in {
                    "RELOCATE_PROJECT.sh",
                    "verify_v015_3_backup.py",
                }
            ):
                stale_absolute.append(str(path.relative_to(target)))
        broken_references = []
        for path in target.rglob("*.usda"):
            text = path.read_text(encoding="utf-8", errors="ignore")
            for reference in re.findall(r"@([^@]+)@", text):
                if reference.startswith("/") and not Path(reference).is_file():
                    broken_references.append(
                        {
                            "usd": str(path.relative_to(target)),
                            "reference": reference,
                        }
                    )
        smoke_start = None
        smoke_status = {"overall": "NOT_TESTED"}
        smoke_stop = None
        smoke_status_result = None
        if not args.static_only and build.returncode == 0:
            try:
                smoke_start = run(
                    [str(target / "START_V015_3_HEADLESS_MAPPING.sh")],
                    cwd=target,
                    timeout=600,
                )
            except subprocess.TimeoutExpired as exc:
                smoke_start = subprocess.CompletedProcess(
                    args=[str(target / "START_V015_3_HEADLESS_MAPPING.sh")],
                    returncode=124,
                    stdout=(
                        exc.stdout.decode()
                        if isinstance(exc.stdout, bytes)
                        else (exc.stdout or "")
                    ),
                    stderr=(
                        exc.stderr.decode()
                        if isinstance(exc.stderr, bytes)
                        else (exc.stderr or "")
                    )
                    + "\nheadless startup timed out after 600 s",
                )
            if smoke_start.returncode == 0:
                smoke_status_result = run(
                    [str(target / "CHECK_V015_3_STATUS.sh"), "--json"],
                    cwd=target,
                    timeout=60,
                )
                try:
                    smoke_status = json.loads(
                        smoke_status_result.stdout
                    )
                except json.JSONDecodeError:
                    smoke_status = {
                        "overall": "INVALID",
                        "stdout": smoke_status_result.stdout[-2000:],
                    }
            smoke_stop = run(
                [str(target / "STOP_V015_3_ALL.sh")],
                cwd=target,
                timeout=180,
            )
            cleanup_owned_processes(target)
        checks = {
            "all_package_hashes_match": all(
                row["sha256_matches"] for row in package_checks.values()
            ),
            "portable_extracts": extract_portable.returncode == 0,
            "assets_extract": extract_assets.returncode == 0,
            "relocation_succeeds": relocate.returncode == 0,
            "ros_workspace_builds": build.returncode == 0,
            "no_stale_original_project_paths": not stale_absolute,
            "all_usd_absolute_references_exist": not broken_references,
            "headless_sensor_smoke": (
                smoke_start is not None
                and smoke_start.returncode == 0
                and smoke_status.get("overall") == "RUNNING"
                and smoke_stop is not None
                and smoke_stop.returncode == 0
            ),
        }
        static_checks = {
            key: value
            for key, value in checks.items()
            if key != "headless_sensor_smoke"
        }
        result = {
            "schema": "S-ROS-FUSION-01-V015-3-PORTABLE-MIGRATION-001",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "status": (
                "V015_3_RELOCATED_BUILD_AND_HEADLESS_SMOKE_PASS"
                if all(checks.values())
                else "V015_3_RELOCATED_BUILD_PASS_SMOKE_BLOCKED"
                if all(static_checks.values())
                else "V015_3_RELOCATED_MIGRATION_FAIL"
            ),
            "package_checks": package_checks,
            "checks": checks,
            "extract": {
                "portable": {
                    "returncode": extract_portable.returncode,
                    "stderr": extract_portable.stderr[-2000:],
                },
                "assets": {
                    "returncode": extract_assets.returncode,
                    "stderr": extract_assets.stderr[-2000:],
                },
            },
            "relocation": {
                "returncode": relocate.returncode,
                "stdout": relocate.stdout[-4000:],
                "stderr": relocate.stderr[-4000:],
            },
            "build": {
                "returncode": build.returncode,
                "stdout": build.stdout[-6000:],
                "stderr": build.stderr[-4000:],
            },
            "smoke": {
                "start_returncode": (
                    smoke_start.returncode if smoke_start else None
                ),
                "start_stdout": (
                    smoke_start.stdout[-12000:] if smoke_start else ""
                ),
                "start_stderr": (
                    smoke_start.stderr[-6000:] if smoke_start else ""
                ),
                "status": smoke_status,
                "status_stdout": (
                    smoke_status_result.stdout[-4000:]
                    if smoke_status_result
                    else ""
                ),
                "stop_returncode": (
                    smoke_stop.returncode if smoke_stop else None
                ),
            },
            "stale_absolute_files": stale_absolute,
            "broken_usd_references": broken_references,
            "scope": (
                "Same host, different absolute extraction paths. Cross-device "
                "migration remains NOT_TESTED."
            ),
        }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    raise SystemExit(0 if all(checks.values()) else 1)


if __name__ == "__main__":
    main()
