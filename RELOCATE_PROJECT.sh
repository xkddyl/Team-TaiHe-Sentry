#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
TARGET="${1:-$ROOT}"
ASSET_ROOT="${2:-$TARGET/assets/backup}"
TARGET="$(realpath -m "$TARGET")"
ASSET_ROOT="$(realpath -m "$ASSET_ROOT")"
python3 - "$ROOT" "$TARGET" "$ASSET_ROOT" <<'PY'
import json
import hashlib
import os
import re
import sys
from pathlib import Path

project = Path(sys.argv[1]).resolve()
target = Path(sys.argv[2]).resolve()
assets = Path(sys.argv[3]).resolve()
old_root = "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
replacements = [
    (
        "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106",
        str(assets / "robot/mid360_specialist_20261106"),
    ),
    (
        "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2",
        str(assets / "robot/Sentry_fixed_2"),
    ),
    (
        "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3",
        str(target),
    ),
    (
        "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated",
        str(assets / "upstream"),
    ),
    (
        "/home/xkddyl/RmNature/project/RMUL2027_IsaacSim_PreRL_Starter/RMUL2027_IsaacSim_PreRL",
        str(assets / "field"),
    ),
    (
        "/home/xkddyl/RoboMaster/OpenCalib_Isaac",
        str(assets / "opencalib"),
    ),
    (
        "/home/xkddyl/RoboMaster/tool",
        str(assets / "hardware"),
    ),
    (old_root, str(target)),
]
replacements.sort(key=lambda item: len(item[0]), reverse=True)
extensions = {
    ".py", ".sh", ".md", ".json", ".yaml", ".yml", ".usda",
    ".usd", ".urdf", ".rviz", ".txt", ".xml", ".cfg",
}
changed = []
for path in project.rglob("*"):
    if not path.is_file() or path.suffix.lower() not in extensions:
        continue
    if path.name in {
        "RELOCATE_PROJECT.sh",
        "audit_portable_paths.py",
        "finalize_remote_recovery.py",
    }:
        continue
    if "ros2_ws/build" in path.parts or "ros2_ws/install" in path.parts:
        continue
    try:
        text = path.read_text(encoding="utf-8")
    except UnicodeDecodeError:
        continue
    updated = text
    for old, new in replacements:
        updated = re.sub(
            re.escape(old) + r"(?![A-Za-z0-9_.-])",
            lambda _match: new,
            updated,
        )
    if updated != text:
        path.write_text(updated, encoding="utf-8")
        changed.append(str(path.relative_to(project)))
config_path = project / "config/S_ROS_FUSION_01_V014_2.json"
if config_path.is_file():
    payload = json.loads(config_path.read_text(encoding="utf-8"))
    for scene_key, hash_key in (
        ("scene", "scene_sha256"),
        ("mapping_scene", "mapping_scene_sha256"),
    ):
        scene = Path(payload[scene_key])
        if scene.is_file():
            payload[hash_key] = hashlib.sha256(scene.read_bytes()).hexdigest()
    config_path.write_text(
        json.dumps(payload, indent=2) + "\n",
        encoding="utf-8",
    )
(project / "config/paths.local.yaml").write_text(
    "\n".join([
        f"project_root: {target}",
        f"asset_root: {assets}",
    ]) + "\n",
    encoding="utf-8",
)
(project / ".env.local.example").write_text(
    f"SENTRY_PROJECT_ROOT={target}\nSENTRY_ASSET_ROOT={assets}\n"
    "ROS_DOMAIN_ID=57\nRMW_IMPLEMENTATION=rmw_fastrtps_cpp\n"
    "SENTRY_RELEASE_TAG=v015.3-handoff.2\n"
    "SENTRY_HARDWARE_DOCS_ROOT=/path/to/authorized/hardware-documents\n",
    encoding="utf-8",
)
print(json.dumps({"status": "RELOCATED", "root": str(target), "assets": str(assets), "changed_files": len(changed)}))
PY
