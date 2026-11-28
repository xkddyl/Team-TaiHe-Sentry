#!/usr/bin/env python3
"""Create asset, portable-project and acceptance backup sets."""

from __future__ import annotations

import hashlib
import json
import shutil
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT.parent
SPECIALIST = GENERATED.parent
ROBOT = SPECIALIST.parent
BACKUPS = Path("/home/xkddyl/RoboMaster/Engineering_Backups")
FIELD = Path(
    "/home/xkddyl/RmNature/project/RMUL2027_IsaacSim_PreRL_Starter/"
    "RMUL2027_IsaacSim_PreRL"
)
OPENCALIB = Path("/home/xkddyl/RoboMaster/OpenCalib_Isaac")
HARDWARE = Path("/home/xkddyl/RoboMaster/tool")


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def run(command):
    subprocess.run(command, check=True)


def archive(source, output):
    run(
        [
            "tar",
            "--zstd",
            "-cf",
            str(output),
            "-C",
            str(source.parent),
            source.name,
        ]
    )
    (output.with_suffix(output.suffix + ".sha256")).write_text(
        f"{sha256(output)}  {output.name}\n", encoding="utf-8"
    )
    return {
        "path": str(output),
        "size_bytes": output.stat().st_size,
        "sha256": sha256(output),
    }


def copy(source, destination, excludes=()):
    if not source.exists():
        return
    destination.parent.mkdir(parents=True, exist_ok=True)
    args = ["rsync", "-a"]
    for pattern in excludes:
        args.extend(["--exclude", pattern])
    source_text = str(source) + ("/" if source.is_dir() else "")
    args.extend([source_text, str(destination)])
    run(args)


def main():
    BACKUPS.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    with tempfile.TemporaryDirectory(prefix="v0152_backup_") as directory:
        staging = Path(directory)
        assets_root = staging / "SENTRY_ASSETS_BACKUP"
        portable_root = staging / "SENTRY_V015_2_PORTABLE"
        acceptance_root = staging / "SENTRY_V015_2_ACCEPTANCE"
        for path in (assets_root, portable_root, acceptance_root):
            path.mkdir(parents=True)

        # Package A: source assets and their necessary upstream composition.
        copy(
            ROBOT / "payloads",
            assets_root / "robot/Sentry_fixed_2/payloads/",
            excludes=("generated/", "__pycache__/"),
        )
        for name in ("Sentry_fixed.usda", "Sentry_RMUL2026_Test.usd"):
            source = ROBOT / name
            if source.is_file():
                target = assets_root / "robot/Sentry_fixed_2" / name
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, target)
        copy(
            SPECIALIST / "config",
            assets_root / "robot/mid360_specialist_20261106/config/",
        )
        copy(
            SPECIALIST / "sources",
            assets_root / "robot/mid360_specialist_20261106/sources/",
        )
        for name in ("README.md",):
            source = SPECIALIST / name
            if source.is_file():
                shutil.copy2(
                    source,
                    assets_root
                    / "robot/mid360_specialist_20261106"
                    / name,
                )
        upstream_files = (
            "S-ROS-FUSION-01/scenes/Sentry_S_ROS_FUSION_01_SENSORS_v005.usda",
            "spfi_01_final_integration/scenes/Sentry_Fixed_NoContact_v2.usda",
            "spfi_01_final_integration/physics/RootIsolation.usda",
            "spfi_01_engineering_swerve_v003/scenes/Sentry_Engineering_Swerve_GUI_v004.usda",
            "m_phy_02/20261116_v001/assets/v005/InertiaConvention.usda",
            "m_phy_02/20261116_v001/assets/v005/original/MechanicalPreparation_v004.usda",
            "m_phy_02/20261116_v001/assets/v005/original/RobotBaseline_v004.usdc",
        )
        for relative in upstream_files:
            source = GENERATED / relative
            target = assets_root / "upstream" / relative
            if source.is_file():
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, target)
        for version in (
            "S-ROS-FUSION-01-V014",
            "S-ROS-FUSION-01-V014-2",
            "S-ROS-FUSION-01-V015",
        ):
            copy(
                GENERATED / version / "scenes",
                assets_root / "upstream" / version / "scenes/",
                excludes=("__pycache__/", "*.pyc"),
            )
        for name in ("assets", "scenes", "config", "scripts", "docs"):
            copy(
                FIELD / name,
                assets_root / "field" / name / "",
                excludes=("__pycache__/", "*.pyc"),
            )
        for name in ("README.md", "pyproject.toml"):
            if (FIELD / name).is_file():
                shutil.copy2(FIELD / name, assets_root / "field" / name)
        copy(
            OPENCALIB,
            assets_root / "opencalib/",
            excludes=("__pycache__/", "*.pyc"),
        )
        copy(
            HARDWARE,
            assets_root / "hardware/",
            excludes=("__pycache__/", "*.pyc"),
        )
        cad_audit = {
            "robot_step_step": "NOT_PRESENT",
            "robot_sldasm_sldprt": "NOT_PRESENT",
            "robot_usd_usda_usdc": "PRESENT_IN_ROBOT_AND_UPSTREAM",
            "mid360_step": "PRESENT_IN_SPECIALIST_SOURCES",
            "camera_and_lidar_documents": "PRESENT_IN_HARDWARE",
        }
        (assets_root / "CAD_AUDIT.json").write_text(
            json.dumps(cad_audit, indent=2) + "\n", encoding="utf-8"
        )
        (assets_root / "README.md").write_text(
            "# Sentry V015.2 Asset Backup\n\n"
            "Local backup of robot USD, mechanical payloads, MID-360S CAD, "
            "official 3V3 field, OpenCalib boards and hardware documents.\n\n"
            "No original SLDASM/SLDPRT/STEP robot assembly was found. "
            "The available MID-360S STEP sources are included. No ownership "
            "or redistribution permission is implied by this local backup.\n",
            encoding="utf-8",
        )

        # Package B: runnable project without caches, installed builds or raw logs.
        run(
            [
                "rsync",
                "-a",
                "--exclude",
                "headless_runs/",
                "--exclude",
                "gui_runs/",
                "--exclude",
                "runtime/",
                "--exclude",
                "ros2_ws/build/",
                "--exclude",
                "ros2_ws/install/",
                "--exclude",
                "ros2_ws/log/",
                "--exclude",
                "__pycache__/",
                "--exclude",
                "*.pyc",
                "--exclude",
                ".pytest_cache/",
                "--exclude",
                "maintenance/.staging*",
                f"{ROOT}/",
                f"{portable_root}/",
            ]
        )
        portable_assets = portable_root / "assets/backup"
        portable_assets.parent.mkdir(parents=True, exist_ok=True)
        (portable_root / "assets/README.md").write_text(
            "# External asset backup\n\n"
            "Extract `SENTRY_ASSETS_BACKUP.tar.zst` to this directory as "
            "`assets/backup/SENTRY_ASSETS_BACKUP`, then run "
            "`RELOCATE_PROJECT.sh <new-project-root> <new-assets-root>`.\n",
            encoding="utf-8",
        )
        # Package C: formal evidence only.
        for name in ("reports", "calibration", "maps", "evaluation"):
            copy(ROOT / name, acceptance_root / name)
        (acceptance_root / "videos").mkdir(exist_ok=True)
        for video in sorted((ROOT / "videos").glob("V015_2*.mp4")):
            shutil.copy2(
                video.resolve(),
                acceptance_root / "videos" / video.name,
            )
        for relative in (
            "runs/final",
            "runs/robot_model",
            "runs/lidar_geometry",
            "runs/full_field_mapping",
            "runs/pose_graph",
            "runs/occupancy_mapping",
            "runs/speed_spike",
            "runs/v014_1_speed",
            "runs/v014_1_dynamic",
            "runs/camera_performance",
            "runs/v015_2_dynamic_fusion",
            "runs/dynamic_projection_accuracy",
            "runs/occlusion",
            "runs/v015_2_motion_soak",
            "runs/shutdown_validation",
        ):
            copy(ROOT / relative, acceptance_root / relative)
        (acceptance_root / "FORMAL_RESULTS.md").write_text(
            "# V015.2 Formal Acceptance Data\n\n"
            "Reports, calibration datasets, formal maps, trajectory results "
            "and final video indices. Large historical logs are referenced by "
            "the project backup instead of being duplicated.\n",
            encoding="utf-8",
        )

        package_a = archive(
            assets_root, BACKUPS / "SENTRY_ASSETS_BACKUP.tar.zst"
        )
        package_b = archive(
            portable_root,
            BACKUPS / "SENTRY_V015_2_PORTABLE.tar.zst",
        )
        package_c = archive(
            acceptance_root,
            BACKUPS / "SENTRY_V015_2_ACCEPTANCE.tar.zst",
        )
        manifest = {
            "schema": "S-ROS-FUSION-01-V015-3-BACKUP-MANIFEST-001",
            "created_at": timestamp,
            "packages": {
                "assets": package_a,
                "portable": package_b,
                "acceptance": package_c,
            },
            "same_disk_warning": (
                "All backups reside on the same local SSD and do not protect "
                "against whole-disk failure."
            ),
            "authentication_or_redistribution": (
                "Third-party assets remain local-only unless separate rights "
                "are confirmed."
            ),
        }
        (BACKUPS / "BACKUP_MANIFEST.json").write_text(
            json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
        )
        (BACKUPS / "BACKUP_INDEX.md").write_text(
            "# Engineering Backups\n\n"
            f"- Assets: `{package_a['path']}`\n"
            f"- Portable project: `{package_b['path']}`\n"
            f"- Acceptance data: `{package_c['path']}`\n\n"
            "All packages are on the same physical disk. Copy at least the "
            "asset and portable packages to approved external storage for "
            "whole-disk protection. Restore instructions are inside each "
            "package and in `runs/portable_migration/`.\n",
            encoding="utf-8",
        )
        print(json.dumps(manifest))


if __name__ == "__main__":
    main()
