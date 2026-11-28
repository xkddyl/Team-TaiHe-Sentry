"""Open OpenCalib scenes in RTX, capture each, and restore the V014.2 stage."""

from __future__ import annotations

import json
import time
from datetime import datetime, timezone
from pathlib import Path

import omni.timeline
import omni.usd
from pxr import UsdGeom, UsdPhysics


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = Path("/home/xkddyl/RoboMaster/OpenCalib_Isaac")
OUTPUT = ROOT / "runs/opencalib_import"
RESTORE = ROOT / "scenes/Sentry_V014_2_RMUL2027_3V3.usda"
SCENES = {
    "Inspection": PACKAGE / "scenes/Inspection.usda",
    "Intrinsics": PACKAGE / "scenes/Intrinsics.usda",
    "Joint": PACKAGE / "scenes/Joint.usda",
}


async def capture_scene(name, path):
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.rendering_manager import ViewportManager
    from omni.kit.viewport.utility import (
        capture_viewport_to_file,
        get_active_viewport,
    )

    context = omni.usd.get_context()
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    context.close_stage()
    await app_utils.update_app_async(steps=8)
    if not context.open_stage(str(path)):
        raise RuntimeError(f"scene open failed: {path}")
    await app_utils.update_app_async(steps=120)
    stage = context.get_stage()
    viewport = get_active_viewport()
    camera_path = "/World/Camera"
    camera_prim = stage.GetPrimAtPath(camera_path)
    if camera_prim and camera_prim.IsValid():
        viewport.set_active_camera(camera_path)
    ViewportManager.set_resolution((1440, 900))
    await app_utils.update_app_async(steps=30)
    image = OUTPUT / f"{name}_RTX.png"
    await capture_viewport_to_file(
        viewport, file_path=str(image), is_hdr=False
    ).wait_for_result()
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        await app_utils.update_app_async(steps=2)
        if image.is_file() and image.stat().st_size > 0:
            break
    meshes = [prim for prim in stage.Traverse() if prim.IsA(UsdGeom.Mesh)]
    collision_meshes = [
        prim for prim in meshes if prim.HasAPI(UsdPhysics.CollisionAPI)
    ]
    physics_scenes = [
        prim for prim in stage.Traverse()
        if prim.GetTypeName() == "PhysicsScene"
    ]
    return {
        "name": name,
        "path": str(path),
        "status": (
            "PASS"
            if image.is_file()
            and image.stat().st_size > 0
            and meshes
            and collision_meshes
            else "FAIL"
        ),
        "stage_url": context.get_stage_url(),
        "meters_per_unit": UsdGeom.GetStageMetersPerUnit(stage),
        "up_axis": UsdGeom.GetStageUpAxis(stage),
        "mesh_count": len(meshes),
        "collision_mesh_count": len(collision_meshes),
        "physics_scene_count": len(physics_scenes),
        "camera_prim": camera_path
        if camera_prim and camera_prim.IsValid()
        else None,
        "screenshot": str(image),
        "screenshot_bytes": image.stat().st_size if image.is_file() else 0,
    }


async def main():
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.rendering_manager import ViewportManager

    OUTPUT.mkdir(parents=True, exist_ok=True)
    results = []
    error = None
    try:
        for name, path in SCENES.items():
            results.append(await capture_scene(name, path))
    except Exception as exc:
        error = repr(exc)
    finally:
        context = omni.usd.get_context()
        context.close_stage()
        await app_utils.update_app_async(steps=8)
        if not context.open_stage(str(RESTORE)):
            error = (error or "") + "; failed to restore V014.2 stage"
        await app_utils.update_app_async(steps=120)
        ViewportManager.set_resolution((1280, 720))
        ViewportManager.set_camera_view(
            "/OmniverseKit_Persp",
            eye=[8.8, -10.5, 7.2],
            target=[-0.6, 0.6, 0.25],
        )
        await app_utils.update_app_async(steps=30)
    passed = (
        error is None
        and len(results) == 3
        and all(row["status"] == "PASS" for row in results)
    )
    report = {
        "schema": "S-ROS-FUSION-01-V015-3-OPENCALIB-RTX-001",
        "status": "OPENCALIB_RTX_IMPORT_PASS" if passed else "OPENCALIB_RTX_IMPORT_FAIL",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "package": str(PACKAGE),
        "scenes": results,
        "error": error,
        "restored_stage": omni.usd.get_context().get_stage_url(),
        "scope": (
            "Native OpenUSD reference loading and RTX viewport rendering; "
            "robot-camera observability is validated in the V014.2 calibration scene."
        ),
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(report, ensure_ascii=False))


await main()
