#!/usr/bin/env python3
"""Refresh portable/acceptance packages while retaining verified assets."""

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
MANIFEST = BACKUPS / "BACKUP_MANIFEST.json"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def archive(source, output):
    subprocess.run(
        [
            "tar",
            "--zstd",
            "-cf",
            str(output),
            "-C",
            str(source.parent),
            source.name,
        ],
        check=True,
    )
    (output.with_suffix(output.suffix + ".sha256")).write_text(
        f"{sha256(output)}  {output.name}\n", encoding="utf-8"
    )
    return {
        "path": str(output),
        "size_bytes": output.stat().st_size,
        "sha256": sha256(output),
    }


def copy(source, destination):
    destination.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        ["rsync", "-a", str(source) + "/", str(destination)],
        check=True,
    )


def main():
    existing = json.loads(MANIFEST.read_text(encoding="utf-8"))
    with tempfile.TemporaryDirectory(prefix="v0152_refresh_") as directory:
        stage = Path(directory)
        portable = stage / "SENTRY_V015_2_PORTABLE"
        acceptance = stage / "SENTRY_V015_2_ACCEPTANCE"
        portable.mkdir()
        acceptance.mkdir()
        subprocess.run(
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
                str(ROOT) + "/",
                str(portable) + "/",
            ],
            check=True,
        )
        portable_assets = portable / "assets/backup"
        portable_assets.parent.mkdir(parents=True, exist_ok=True)
        for name in ("reports", "calibration", "maps", "evaluation"):
            copy(ROOT / name, acceptance / name)
        (acceptance / "videos").mkdir(exist_ok=True)
        for video in sorted((ROOT / "videos").glob("V015_2*.mp4")):
            shutil.copy2(video.resolve(), acceptance / "videos" / video.name)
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
            copy(ROOT / relative, acceptance / relative)
        (acceptance / "FORMAL_RESULTS.md").write_text(
            "# V015.2 Formal Acceptance Data\n\n"
            "Reports, calibration, maps, trajectories and videos generated "
            "from actual runs. Replay videos are labelled.\n",
            encoding="utf-8",
        )
        portable_package = archive(
            portable, BACKUPS / "SENTRY_V015_2_PORTABLE.tar.zst"
        )
        acceptance_package = archive(
            acceptance, BACKUPS / "SENTRY_V015_2_ACCEPTANCE.tar.zst"
        )
    manifest = {
        "schema": "S-ROS-FUSION-01-V015-3-BACKUP-MANIFEST-001",
        "refreshed_at": datetime.now(timezone.utc).isoformat(),
        "packages": {
            "assets": existing["packages"]["assets"],
            "portable": portable_package,
            "acceptance": acceptance_package,
        },
        "same_disk_warning": existing.get("same_disk_warning"),
        "authentication_or_redistribution": existing.get(
            "authentication_or_redistribution"
        ),
    }
    MANIFEST.write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(manifest))


if __name__ == "__main__":
    main()
