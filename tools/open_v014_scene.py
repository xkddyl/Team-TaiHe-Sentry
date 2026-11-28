"""Open or safely reuse the isolated V014 3V3 competition scene."""

from __future__ import annotations

import hashlib
import json
from datetime import datetime, timezone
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
OUTPUT = ROOT / "runs/v014_open_scene"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


async def main():
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.rendering_manager import ViewportManager
    from isaacsim.core.simulation_manager import SimulationManager
    from omni.kit.viewport.utility import (
        capture_viewport_to_file,
        get_active_viewport,
    )

    OUTPUT.mkdir(parents=True, exist_ok=True)
    timeline = omni.timeline.get_timeline_interface()
    context = omni.usd.get_context()
    scene_hash = sha256(SCENE)
    if scene_hash != CONFIG["scene_sha256"]:
        raise RuntimeError("V014 3V3 scene hash differs from the runtime contract")
    old = context.get_stage()
    old_url = context.get_stage_url()
    timeline_before = bool(timeline.is_playing())
    root_dirty_before = bool(old and old.GetRootLayer().dirty)
    session_dirty_before = bool(
        old and old.GetSessionLayer() and old.GetSessionLayer().dirty
    )
    reused = False
    if old and not old.GetRootLayer().anonymous:
        old_path = Path(old.GetRootLayer().identifier).resolve()
        if old_path == SCENE.resolve():
            reused = True
        else:
            timeline.stop()
            root_dirty_before = bool(old.GetRootLayer().dirty)
            session_dirty_before = bool(
                old.GetSessionLayer() and old.GetSessionLayer().dirty
            )
    if not reused:
        timeline.stop()
        context.close_stage()
        await app_utils.update_app_async(steps=8)
        if not context.open_stage(str(SCENE)):
            raise RuntimeError("V014 3V3 scene open failed")
        await app_utils.update_app_async(steps=120)
        if SimulationManager.get_active_physics_engine() != "physx":
            SimulationManager.switch_physics_engine("physx")
        SimulationManager.setup_simulation(dt=1 / 480, device="cpu")
        ViewportManager.set_resolution((1280, 720))
        ViewportManager.set_camera_view(
            "/OmniverseKit_Persp",
            eye=[8.8, -10.5, 7.2],
            target=[-0.6, 0.6, 0.25],
        )
        await app_utils.update_app_async(steps=30)
    current = context.get_stage()
    current_path = (
        Path(current.GetRootLayer().identifier).resolve() if current else None
    )
    screenshot = OUTPUT / "GUI_V014_2_READY.png"
    await capture_viewport_to_file(
        get_active_viewport(),
        file_path=str(screenshot),
        is_hdr=False,
    ).wait_for_result()
    for _ in range(40):
        if screenshot.is_file() and screenshot.stat().st_size > 0:
            break
        await app_utils.update_app_async(steps=2)
    result = {
        "status": (
        "V014_2_SCENE_REUSE_PASS"
        if reused
        else "V014_2_SCENE_OPEN_PASS"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "previous_stage": old_url,
        "stage": context.get_stage_url(),
        "stage_sha256": scene_hash,
        "reused_existing_session": reused,
        "timeline_before": timeline_before,
        "timeline_playing": bool(timeline.is_playing()),
        "root_dirty_before": root_dirty_before,
        "root_dirty_after": bool(current and current.GetRootLayer().dirty),
        "session_dirty_before": session_dirty_before,
        "session_dirty_after": bool(
            current
            and current.GetSessionLayer()
            and current.GetSessionLayer().dirty
        ),
        "screenshot": str(screenshot),
        "checks": {
            "v014_3v3_loaded": bool(
                current_path and current_path == SCENE.resolve()
            ),
            "scene_hash_matches": scene_hash == CONFIG["scene_sha256"],
            "timeline_preserved_when_reused": (
                bool(timeline.is_playing()) == timeline_before
                if reused
                else not timeline.is_playing()
            ),
            "screenshot_written": screenshot.is_file()
            and screenshot.stat().st_size > 0,
        },
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result))


await main()
