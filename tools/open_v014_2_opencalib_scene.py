"""Open the isolated OpenCalib calibration stage."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import omni.timeline
import omni.usd


ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2_OPENCALIB.json").read_text(
        encoding="utf-8"
    )
)
SCENE = Path(CONFIG["scene"])
OUTPUT = ROOT / "runs/opencalib_scene/OPEN_RESULT.json"


async def main():
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.rendering_manager import ViewportManager
    from isaacsim.core.simulation_manager import SimulationManager

    context = omni.usd.get_context()
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    context.close_stage()
    await app_utils.update_app_async(steps=8)
    if not context.open_stage(str(SCENE)):
        raise RuntimeError("OpenCalib scene open failed")
    await app_utils.update_app_async(steps=120)
    if SimulationManager.get_active_physics_engine() != "physx":
        SimulationManager.switch_physics_engine("physx")
    ViewportManager.set_resolution((1280, 720))
    ViewportManager.set_camera_view(
        "/OmniverseKit_Persp",
        eye=[6.2, -5.2, 2.3],
        target=[4.9, -1.0, 0.8],
    )
    await app_utils.update_app_async(steps=30)
    stage = context.get_stage()
    result = {
        "status": "V014_2_OPENCALIB_SCENE_OPEN_PASS",
        "stage": context.get_stage_url(),
        "scene_sha256": hashlib.sha256(SCENE.read_bytes()).hexdigest(),
        "timeline_playing": bool(timeline.is_playing()),
        "physics_scene_count": sum(
            1 for prim in stage.Traverse()
            if prim.GetTypeName() == "PhysicsScene"
        ),
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result))


await main()
