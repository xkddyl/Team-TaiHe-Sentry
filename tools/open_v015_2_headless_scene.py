"""Open the V015.2 stage without creating an interactive viewport."""

from __future__ import annotations

import hashlib
import json
import os
from datetime import datetime, timezone
from pathlib import Path

import omni.timeline
import omni.usd
from pxr import Usd


ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/headless_validation/OPEN_RESULT.json"
MODE_FILE = ROOT / "runtime/mode.json"
MODE = (
    json.loads(MODE_FILE.read_text(encoding="utf-8")).get("mode", "fusion")
    if MODE_FILE.is_file()
    else "fusion"
)
def resolve_path(value):
    path = Path(os.path.expandvars(str(value)))
    return path.resolve() if path.is_absolute() else (ROOT / path).resolve()


SCENE = resolve_path(
    CONFIG["mapping_scene"] if MODE == "mapping" else CONFIG["scene"]
)
EXPECTED_SCENE_SHA256 = (
    CONFIG["mapping_scene_sha256"]
    if MODE == "mapping"
    else CONFIG["scene_sha256"]
)


async def main():
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.simulation_manager import SimulationManager

    timeline = omni.timeline.get_timeline_interface()
    context = omni.usd.get_context()
    timeline.stop()
    context.close_stage()
    await app_utils.update_app_async(steps=8)
    if not context.open_stage(str(SCENE)):
        raise RuntimeError("Headless V015.2 stage open failed")
    await app_utils.update_app_async(steps=120)
    if SimulationManager.get_active_physics_engine() != "physx":
        SimulationManager.switch_physics_engine("physx")
    SimulationManager.setup_simulation(dt=1 / 480, device="cpu")
    camera_enabled = MODE in {"fusion", "acceptance", "recording", "gui_inspection"}
    stage = context.get_stage()
    camera_path = (
        "/Sentry/Geometry/base_link/yaw1_Link/pitch_Link/"
        "camera_link/camera_optical"
    )
    camera_graph_path = "/World/SRosFusion01/ROS2Camera"
    if not camera_enabled:
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for path in (
                camera_path,
                camera_graph_path,
                "/Render/OmniverseKit/HydraTextures/Replicator_01",
                "/Render/PostProcess/SDGPipeline/"
                "Replicator_01_NodeWriterWriter",
                "/Render/PostProcess/SDGPipeline/"
                "Replicator_01_NodeWriterWriter_01",
            ):
                prim = stage.GetPrimAtPath(path)
                if prim and prim.IsValid():
                    prim.SetActive(False)
    timeline.play()
    await app_utils.update_app_async(steps=20)
    scene_hash = hashlib.sha256(SCENE.read_bytes()).hexdigest()
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-HEADLESS-OPEN-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": "V015_2_HEADLESS_SCENE_OPEN_PASS",
        "stage": context.get_stage_url(),
        "scene_sha256": scene_hash,
        "configured_scene_sha256": EXPECTED_SCENE_SHA256,
        "timeline_playing": bool(timeline.is_playing()),
        "physics_engine": SimulationManager.get_active_physics_engine(),
        "physics_dt_s": 1 / 480,
        "headless": MODE != "gui_inspection",
        "mode": MODE,
        "camera_render_enabled": camera_enabled,
        "camera_prim_active": bool(
            stage.GetPrimAtPath(camera_path).IsActive()
        ),
        "camera_graph_active": bool(
            stage.GetPrimAtPath(camera_graph_path).IsActive()
        ),
        "physics_scene_count": sum(
            1
            for prim in stage.Traverse()
            if prim.GetTypeName() == "PhysicsScene"
        ),
    }
    if (
        result["scene_sha256"] != result["configured_scene_sha256"]
        or not result["timeline_playing"]
        or result["physics_engine"] != "physx"
    ):
        result["status"] = "V015_2_HEADLESS_SCENE_OPEN_FAIL"
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result))
    if result["status"].endswith("FAIL"):
        raise SystemExit(1)


await main()
