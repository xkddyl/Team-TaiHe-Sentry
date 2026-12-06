#!/usr/bin/env python3
"""Create deduplicated V015.3 portable and acceptance archives."""

from __future__ import annotations

import hashlib
import json
import shutil
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BACKUPS = Path("/home/xkddyl/RoboMaster/Engineering_Backups")
ASSET_ARCHIVE = BACKUPS / "SENTRY_ASSETS_BACKUP.tar.zst"


def sha256(path: Path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def rsync(source: Path, destination: Path, excludes=()):
    if not source.exists():
        return
    destination.mkdir(parents=True, exist_ok=True)
    command = ["rsync", "-a"]
    for pattern in excludes:
        command.extend(["--exclude", pattern])
    command.extend([str(source) + "/", str(destination) + "/"])
    subprocess.run(command, check=True)


def archive(staging_root: Path, package_root: Path, output: Path):
    subprocess.run(
        [
            "tar",
            "--zstd",
            "-cf",
            str(output),
            "-C",
            str(staging_root),
            package_root.name,
        ],
        check=True,
    )
    listing = subprocess.run(
        ["tar", "--zstd", "-tf", str(output)],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.splitlines()
    receipt = {
        "path": str(output),
        "size_bytes": output.stat().st_size,
        "sha256": sha256(output),
        "entry_count": len(listing),
    }
    output.with_suffix(output.suffix + ".sha256").write_text(
        f"{receipt['sha256']}  {output.name}\n",
        encoding="utf-8",
    )
    return receipt


def main():
    BACKUPS.mkdir(parents=True, exist_ok=True)
    if not ASSET_ARCHIVE.is_file():
        raise RuntimeError(f"protected asset archive missing: {ASSET_ARCHIVE}")
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    portable_name = "SENTRY_V015_3_PORTABLE"
    acceptance_name = "SENTRY_V015_3_ACCEPTANCE"
    with tempfile.TemporaryDirectory(prefix="v0153_backup_") as directory:
        staging = Path(directory)
        portable = staging / portable_name
        portable.mkdir()
        rsync(
            ROOT,
            portable,
            excludes=(
                ".git/",
                "headless_runs/",
                "gui_runs/",
                "runtime/",
                "assets/external/",
                "manifests/release_downloads/",
                "ros2_ws/build/",
                "ros2_ws/install/",
                "ros2_ws/log/",
                "__pycache__/",
                "*.pyc",
                ".pytest_cache/",
                "tmp/",
            ),
        )
        (portable / "BACKUP_SOURCE.json").write_text(
            json.dumps(
                {
                    "source_project": str(ROOT),
                    "asset_archive": str(ASSET_ARCHIVE),
                    "asset_archive_sha256": sha256(ASSET_ARCHIVE),
                    "portable_does_not_copy_isaac_sim": True,
                    "portable_does_not_copy_assets": True,
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )

        acceptance = staging / acceptance_name
        acceptance.mkdir()
        for name in ("reports", "calibration", "maps", "evaluation", "videos"):
            rsync(ROOT / name, acceptance / name)
        rsync(
            ROOT / "baseline_v015_2",
            acceptance / "baseline_v015_2",
        )
        evidence_directories = (
            "runs/final",
            "runs/headless_validation",
            "runs/full_field_mapping",
            "runs/occupancy_root_cause",
            "runs/occupancy_mapping",
            "runs/pose_graph_truth_eval",
            "runs/occlusion",
            "runs/occlusion_root_cause",
            "runs/lidar_scan_ab",
            "runs/cad_inventory",
            "runs/v014_1_speed",
            "runs/v014_1_dynamic",
            "runs/v015_imu",
            "runs/v015_relocalization",
            "runs/tf_audit",
            "runs/v015_2_motion_soak",
            "runs/shutdown_validation",
            "runs/portable_migration",
        )
        for relative in evidence_directories:
            rsync(ROOT / relative, acceptance / relative)
        for name in (
            "STATUS.json",
            "TEST_MATRIX.json",
            "ENGINEERING_ASSUMPTIONS.json",
            "REPORT_INDEX.md",
            "REPORT_INDEX.json",
            "VIDEO_INDEX.md",
            "MAP_INDEX.md",
            "CALIBRATION_INDEX.md",
            "ARTIFACT_MANIFEST.json",
            "GITHUB_RELEASE_STATUS.json",
        ):
            source = ROOT / name
            if not source.exists():
                migration = json.loads((ROOT / "manifests/FINAL_PATH_MIGRATION.json").read_text())
                source = ROOT / next((r["new"] for r in migration["migrations"] if r["old"] == name), name)
            if source.is_file():
                shutil.copy2(source, acceptance / name)
        (acceptance / "FORMAL_RESULTS.md").write_text(
            "# V015.3 Formal Acceptance Data\n\n"
            "Reports, calibration, maps, trajectories, performance evidence, "
            "failed receipts and final videos. Runtime/build trees and "
            "duplicate historical large logs are intentionally excluded.\n",
            encoding="utf-8",
        )

        portable_package = archive(
            staging,
            portable,
            BACKUPS / f"{portable_name}.tar.zst",
        )
        acceptance_package = archive(
            staging,
            acceptance,
            BACKUPS / f"{acceptance_name}.tar.zst",
        )
    asset_package = {
        "path": str(ASSET_ARCHIVE),
        "size_bytes": ASSET_ARCHIVE.stat().st_size,
        "sha256": sha256(ASSET_ARCHIVE),
    }
    manifest = {
        "schema": "S-ROS-FUSION-01-V015-3-BACKUP-MANIFEST-001",
        "created_at": timestamp,
        "packages": {
            "assets": asset_package,
            "portable": portable_package,
            "acceptance": acceptance_package,
        },
        "packages_b": {
            "portable": portable_package,
        },
        "packages_c": {
            "acceptance": acceptance_package,
        },
        "same_disk_warning": (
            "All packages reside on the same local SSD. They do not protect "
            "against whole-disk failure."
        ),
        "redistribution": (
            "Local backup only. No authorization to publish robot CAD, field "
            "assets, hardware documents or third-party material is implied."
        ),
    }
    (BACKUPS / "BACKUP_MANIFEST.json").write_text(
        json.dumps(manifest, indent=2) + "\n",
        encoding="utf-8",
    )
    (BACKUPS / "BACKUP_INDEX.md").write_text(
        "# Engineering Backups\n\n"
        f"- Assets (reused): `{asset_package['path']}`\n"
        f"- V015.3 portable: `{portable_package['path']}`\n"
        f"- V015.3 acceptance: `{acceptance_package['path']}`\n\n"
        "All packages are same-disk copies. Copy approved packages to "
        "external storage for whole-disk protection.\n",
        encoding="utf-8",
    )
    print(json.dumps(manifest))


if __name__ == "__main__":
    main()
