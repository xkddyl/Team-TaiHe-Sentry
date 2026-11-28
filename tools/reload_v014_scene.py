"""Reload the on-disk V014 3V3 stage after an audited scene-layer change."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import omni.timeline
import omni.usd


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
SCENE = Path(CONFIG["scene"])


async def main():
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.rendering_manager import ViewportManager
    from isaacsim.core.simulation_manager import SimulationManager
    from omni.kit.viewport.utility import (
        capture_viewport_to_file,
        get_active_viewport,
    )

    scene_hash = hashlib.sha256(SCENE.read_bytes()).hexdigest()
    if scene_hash != CONFIG["scene_sha256"]:
        raise RuntimeError("scene hash does not match runtime contract")
    timeline = omni.timeline.get_timeline_interface()
    context = omni.usd.get_context()
    timeline.stop()
    context.close_stage()
    await app_utils.update_app_async(steps=8)
    if not context.open_stage(str(SCENE)):
        raise RuntimeError("scene reload failed")
    await app_utils.update_app_async(steps=120)
    ViewportManager.set_resolution((1280, 720))
    ViewportManager.set_camera_view(
        "/OmniverseKit_Persp",
        eye=[8.8, -10.5, 7.2],
        target=[-0.6, 0.6, 0.25],
    )
    await app_utils.update_app_async(steps=30)
    output = ROOT / "runs/v014_open_scene/GUI_V014_2_RELOADED.png"
    output.parent.mkdir(parents=True, exist_ok=True)
    await capture_viewport_to_file(
        get_active_viewport(), file_path=str(output), is_hdr=False
    ).wait_for_result()
    result = {
        "status": "V014_2_SCENE_RELOAD_PASS",
        "scene": str(SCENE),
        "scene_sha256": scene_hash,
        "timeline_playing": bool(timeline.is_playing()),
        "physics_engine": SimulationManager.get_active_physics_engine(),
        "screenshot": str(output),
    }
    print(json.dumps(result))


await main()
