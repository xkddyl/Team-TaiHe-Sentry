#!/usr/bin/env python3
"""Build reviewed remote recovery and historical source archives."""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT.parent
BACKUPS = Path("/home/xkddyl/RoboMaster/Engineering_Backups")
ASSET_SOURCE = BACKUPS / "SENTRY_ASSETS_BACKUP.tar.zst"
OPENCALIB_SOURCE = Path("/home/xkddyl/RoboMaster/OpenCalib_Isaac")
OPENCALIB_LICENSE = Path("/tmp/v0153_opencalib_license/LICENSE")
OUT = BACKUPS


def sha256(path: Path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def run(*args, cwd=None, timeout=600):
    subprocess.run(
        list(args),
        cwd=cwd,
        check=True,
        timeout=timeout,
    )


def copy(source: Path, destination: Path):
    if not source.exists():
        return
    destination.parent.mkdir(parents=True, exist_ok=True)
    if source.is_dir():
        shutil.copytree(source, destination, dirs_exist_ok=True)
    else:
        shutil.copy2(source, destination)


def manifest(root: Path, package: str, provenance: str):
    rows = []
    for path in sorted(root.rglob("*")):
        if path.is_file() and not path.is_symlink():
            rows.append(
                {
                    "path": str(path.relative_to(root)),
                    "size_bytes": path.stat().st_size,
                    "sha256": sha256(path),
                }
            )
    payload = {
        "schema": "TAIHE-SENTRY-RELEASE-ASSET-MANIFEST-001",
        "package": package,
        "created_at": datetime.now(timezone.utc).isoformat(),
        "provenance": provenance,
        "file_count": len(rows),
        "total_bytes": sum(row["size_bytes"] for row in rows),
        "files": rows,
    }
    (root / "FILE_MANIFEST.json").write_text(
        json.dumps(payload, indent=2) + "\n",
        encoding="utf-8",
    )
    sums = "\n".join(
        f"{row['sha256']}  {row['path']}" for row in rows
    )
    (root / "SHA256SUMS").write_text(sums + "\n", encoding="utf-8")
    return payload


def archive(staging: Path, root: Path, name: str, provenance: str):
    payload = manifest(root, name, provenance)
    output = OUT / f"{name}.tar.zst"
    run(
        "tar",
        "--zstd",
        "-cf",
        str(output),
        "-C",
        str(staging),
        root.name,
    )
    listing = subprocess.run(
        ["tar", "--zstd", "-tf", str(output)],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.splitlines()
    result = {
        "path": str(output),
        "size_bytes": output.stat().st_size,
        "sha256": sha256(output),
        "entry_count": len(listing),
        "manifest_file_count": payload["file_count"],
        "manifest_total_bytes": payload["total_bytes"],
        "provenance": provenance,
        "status": "PASS" if listing else "FAIL",
    }
    output.with_suffix(output.suffix + ".sha256").write_text(
        f"{result['sha256']}  {output.name}\n",
        encoding="utf-8",
    )
    return result


def build_robot_assets(staging: Path):
    extracted = staging / "_asset_extract"
    extracted.mkdir()
    run(
        "tar",
        "--zstd",
        "-xf",
        str(ASSET_SOURCE),
        "-C",
        str(extracted),
        "SENTRY_ASSETS_BACKUP/upstream",
    )
    package = staging / "SENTRY_V015_3_ROBOT_RUNTIME_ASSETS"
    package.mkdir()
    copy(
        extracted / "SENTRY_ASSETS_BACKUP/upstream",
        package / "upstream",
    )
    generated_prefix = (
        "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
        "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    )
    field_old = (
        "/home/xkddyl/RmNature/project/"
        "RMUL2027_IsaacSim_PreRL_Starter/RMUL2027_IsaacSim_PreRL/"
    )
    for layer in sorted((package / "upstream").rglob("*.usda")):
        text = layer.read_text(encoding="utf-8")
        changed = text
        for old_path in sorted(
            set(re.findall(re.escape(generated_prefix) + r"[^@\s\"]+", text)),
            key=len,
            reverse=True,
        ):
            relative = old_path[len(generated_prefix):]
            target = package / "upstream" / relative
            replacement = os.path.relpath(target, layer.parent)
            changed = changed.replace(old_path, replacement)
        for old_path in sorted(
            set(re.findall(re.escape(field_old) + r"[^@\s\"]+", text)),
            key=len,
            reverse=True,
        ):
            relative = old_path[len(field_old):]
            if relative == "scenes/rmul2027_arena.usda":
                target = staging / "field/scenes/rmul2027_arena.usda"
            else:
                target = staging / "field" / relative.removeprefix("assets/field/")
            replacement = os.path.relpath(target, layer.parent)
            changed = changed.replace(old_path, replacement)
        if changed != text:
            layer.write_text(changed, encoding="utf-8")
    (package / "README.md").write_text(
        """# Reviewed Robot Runtime Assets

This archive contains only generated upstream scene layers needed to assemble
V0153. It intentionally excludes the robot base, official RMUL2027 field,
OpenCalib, vendor manuals and vendor STEP files.

Recovery obtains reviewed robot CAD/STL source material from the private
`xkddyl/sentry-simulation-assets` repository and the official field from the
public `hxyulin/rm-map-tools` release.

No blanket redistribution right is asserted by this local handoff release.
""",
        encoding="utf-8",
    )
    return archive(
        staging,
        package,
        "SENTRY_V015_3_ROBOT_RUNTIME_ASSETS",
        (
            "Local SENTRY_ASSETS_BACKUP upstream subset; robot CAD/STL and "
            "base USD are cloned from the existing private asset repository"
        ),
    )


def build_opencalib(staging: Path):
    package = staging / "SENTRY_V015_3_OPENCALIB_COMPAT"
    package.mkdir()
    copy(OPENCALIB_SOURCE, package / "opencalib")
    if OPENCALIB_LICENSE.is_file():
        copy(OPENCALIB_LICENSE, package / "LICENSE-Apache-2.0")
    (package / "UPSTREAM.json").write_text(
        json.dumps(
            {
                "repository": "PJLab-ADG/SensorsCalibration",
                "commit": "7fe8d46caac040cbcd89cc65e79e5519df01bcd4",
                "license": "Apache-2.0",
                "local_validation": (
                    "checksums, OpenUSD static validation and Isaac RTX import "
                    "evidence retained by this project"
                ),
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    return archive(
        staging,
        package,
        "SENTRY_V015_3_OPENCALIB_COMPAT",
        "Apache-2.0 upstream SensorsCalibration plus project-generated USD",
    )


def build_history(staging: Path):
    package = staging / "SENTRY_HISTORY_V013_V015_3"
    package.mkdir()
    versions = [
        "S-ROS-FUSION-01",
        "S-ROS-FUSION-01-V014",
        "S-ROS-FUSION-01-V014-1",
        "S-ROS-FUSION-01-V014-2",
        "S-ROS-FUSION-01-V014-3V3",
        "S-ROS-FUSION-01-V015",
        "S-ROS-FUSION-01-V015-1",
        "S-ROS-FUSION-01-V015-2",
        "S-ROS-FUSION-01-V015-3",
    ]
    include_dirs = (
        "config",
        "scenes",
        "scripts",
        "tools",
        "reports",
        "models",
        "ros2_ws/src",
        "calibration",
        "evaluation",
        "maps",
    )
    include_files = (
        "README.md",
        "AGENTS.md",
        "STATUS.json",
        "TEST_MATRIX.json",
        "BLOCKERS.md",
        "HANDOFF.md",
        "ENGINEERING_REPORT_POLICY.md",
        "REPORT_INDEX.md",
        "VIDEO_INDEX.md",
        "MAP_INDEX.md",
        "CALIBRATION_INDEX.md",
    )
    for version in versions:
        source_root = GENERATED / version
        if not source_root.is_dir():
            continue
        destination = package / "versions" / version
        for filename in include_files:
            copy(source_root / filename, destination / filename)
        for dirname in include_dirs:
            source = source_root / dirname
            if not source.is_dir():
                continue
            target = destination / dirname
            target.mkdir(parents=True, exist_ok=True)
            run(
                "rsync",
                "-a",
                "--exclude",
                "__pycache__/",
                "--exclude",
                "*.pyc",
                "--exclude",
                "*.mp4",
                "--exclude",
                "*.mcap",
                "--exclude",
                "*.db3",
                str(source) + "/",
                str(target) + "/",
            )
    for label, path in (
        ("v0152", GENERATED / "S-ROS-FUSION-01-V015-2"),
        ("v0153", ROOT),
    ):
        git_dir = path / ".git"
        if git_dir.is_dir():
            bundle = package / "git" / f"{label}.bundle"
            bundle.parent.mkdir(parents=True, exist_ok=True)
            run("git", "bundle", "create", str(bundle), "--all", cwd=path)
    source = ROOT / "baseline_v015_2"
    if source.is_dir():
        copy(source, package / "baseline_v015_2")
    return archive(
        staging,
        package,
        "SENTRY_HISTORY_V013_V015_3",
        (
            "Curated source/scene/config/report/map history from V013 through "
            "V015.3; large bags, videos, build/install and runtime logs use "
            "their existing referenced evidence stores"
        ),
    )


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    if not ASSET_SOURCE.is_file():
        raise RuntimeError("local protected assets archive is missing")
    with tempfile.TemporaryDirectory(prefix="v0153_release_") as directory:
        staging = Path(directory)
        robot = build_robot_assets(staging)
        opencalib = build_opencalib(staging)
        history = build_history(staging)
    payload = {
        "schema": "TAIHE-SENTRY-REMOTE-ASSET-MANIFEST-001",
        "created_at": datetime.now(timezone.utc).isoformat(),
        "assets": {
            "robot_runtime": robot,
            "opencalib_compat": opencalib,
            "history": history,
        },
        "not_uploaded": {
            "combined_asset_archive": {
                "path": str(ASSET_SOURCE),
                "reason": (
                    "Mixed rights and contains field/vendor material. Reviewed "
                    "subsets are restored from specific authorized sources."
                ),
            },
            "vendor_documents": "No redistribution authorization found.",
            "field_copy": (
                "Use official public release "
                "hxyulin/rm-map-tools@rm2027-assets-20261015"
            ),
        },
    }
    (ROOT / "REMOTE_ASSET_PACKAGES.json").write_text(
        json.dumps(payload, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(payload))


if __name__ == "__main__":
    main()
