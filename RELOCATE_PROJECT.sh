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
import stat
import tempfile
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
# Only project-authored runtime resources are relocatable. Historical receipts,
# manifests, calibration records, maps, external assets and build products are
# never candidates. In particular this does not repair pinned USD dependencies:
# those require a separately reviewed asset revision with its own manifest.
def no_symlink_components(path):
    try:
        relative = path.relative_to(project)
    except ValueError:
        return False
    current = project
    for component in relative.parts:
        current /= component
        if current.is_symlink():
            return False
    return True


def replace_text(path, text):
    # Replace the directory entry rather than writing through a shared hard link
    # into a frozen baseline. Preserve mode bits of an existing active resource.
    if not no_symlink_components(path):
        raise ValueError(f"refusing symlink destination: {path}")
    mode = stat.S_IMODE(path.stat().st_mode) if path.exists() else 0o644
    descriptor, name = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
    temporary = Path(name)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            stream.write(text)
        temporary.chmod(mode)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


# Validate generated destinations before making any changes.
generated = (project / "config/paths.local.yaml", project / ".env.local.example")
for path in generated:
    if not no_symlink_components(path) or (path.exists() and not path.is_file()):
        raise ValueError(f"refusing unsafe generated destination: {path}")
(project / "config").mkdir(exist_ok=True)
patterns = (
    "config/*.rviz",
    "config/S_ROS_FUSION_01_V014.json",
    "config/S_ROS_FUSION_01_V014_2.json",
    "config/S_ROS_FUSION_01_V014_2_OPENCALIB.json",
    "config/paths.yaml",
    "config/v016_project.yaml",
    "scenes/*.usda",
    "scenes/*.usd",
    "models/*.urdf",
    "ros2_ws/src/sentry_slam/config/*.yaml",
    "ros2_ws/src/sentry_fusion/config/*.yaml",
)
candidates = sorted({path for pattern in patterns for path in project.glob(pattern)
                     if no_symlink_components(path) and path.is_file()})
changed = []
for path in candidates:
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
        replace_text(path, updated)
        changed.append(str(path.relative_to(project)))
config_path = project / "config/S_ROS_FUSION_01_V014_2.json"
if config_path in candidates:
    before = config_path.read_text(encoding="utf-8")
    payload = json.loads(before)
    local_scenes = {path for path in candidates if path.parent == project / "scenes"}
    for scene_key, hash_key in (
        ("scene", "scene_sha256"),
        ("mapping_scene", "mapping_scene_sha256"),
    ):
        value = payload.get(scene_key)
        if not isinstance(value, str):
            continue
        scene = Path(value)
        if not scene.is_absolute():
            scene = project / scene
        if scene in local_scenes:
            payload[hash_key] = hashlib.sha256(scene.read_bytes()).hexdigest()
    after = json.dumps(payload, indent=2) + "\n"
    if after != before:
        replace_text(config_path, after)
replace_text(project / "config/paths.local.yaml",
    "\n".join([
        f"project_root: {target}",
        f"asset_root: {assets}",
    ]) + "\n",
)
replace_text(project / ".env.local.example",
    f"SENTRY_PROJECT_ROOT={target}\nSENTRY_ASSET_ROOT={assets}\n"
    "ROS_DOMAIN_ID=57\nRMW_IMPLEMENTATION=rmw_fastrtps_cpp\n"
    "SENTRY_RELEASE_TAG=v015.3-handoff.2\n"
    "SENTRY_HARDWARE_DOCS_ROOT=/path/to/authorized/hardware-documents\n",
)
print(json.dumps({"status": "RELOCATED", "root": str(target), "assets": str(assets), "changed_files": len(changed), "changed_paths": changed, "scope": "project runtime resources only; pinned assets and historical evidence unchanged"}))
PY
