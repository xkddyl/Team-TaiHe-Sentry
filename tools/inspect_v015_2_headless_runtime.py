"""Inspect sensor, render-product and ROS bridge prims in headless mode."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path

import omni.timeline
import omni.usd
from pxr import UsdGeom


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/headless_validation/RUNTIME_INSPECTION.json"


async def main():
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.simulation_manager import SimulationManager

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active Stage")
    timeline = omni.timeline.get_timeline_interface()
    await app_utils.update_app_async(steps=20)
    camera_path = (
        "/Sentry/Geometry/base_link/yaw1_Link/pitch_Link/"
        "camera_link/camera_optical"
    )
    lidar_path = (
        "/Sentry/Geometry/base_link/yaw1_Link/MID360_Mount/"
        "mid360_link/MID360_RTX"
    )
    sensor_prims = []
    render_products = []
    action_graphs = []
    ros_nodes = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        type_name = prim.GetTypeName()
        if prim.HasAPI("OmniSensorGenericLidarCoreAPI") or "camera" in path.lower():
            if path == camera_path or prim.HasAPI(
                "OmniSensorGenericLidarCoreAPI"
            ):
                sensor_prims.append({"path": path, "type": type_name})
        if type_name in {"RenderProduct", "RenderVar"}:
            render_products.append({"path": path, "type": type_name})
        if type_name in {"OmniGraph", "OmniGraphNode"}:
            action_graphs.append({"path": path, "type": type_name})
        if "ROS2" in type_name or "ros2" in path.lower():
            ros_nodes.append({"path": path, "type": type_name})
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-HEADLESS-INSPECTION-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "stage": omni.usd.get_context().get_stage_url(),
        "timeline_playing": bool(timeline.is_playing()),
        "physics_engine": SimulationManager.get_active_physics_engine(),
        "stage_meters_per_unit": UsdGeom.GetStageMetersPerUnit(stage),
        "stage_up_axis": UsdGeom.GetStageUpAxis(stage),
        "camera_prim_exists": bool(stage.GetPrimAtPath(camera_path)),
        "lidar_prim_exists": bool(stage.GetPrimAtPath(lidar_path)),
        "sensor_prims": sensor_prims,
        "render_product_count": len(render_products),
        "render_products": render_products[:100],
        "action_graph_count": len(action_graphs),
        "action_graphs": action_graphs[:100],
        "ros2_related_prim_count": len(ros_nodes),
        "ros2_related_prims": ros_nodes[:100],
    }
    result["status"] = (
        "V015_2_HEADLESS_RUNTIME_INSPECTION_PASS"
        if result["camera_prim_exists"]
        and result["lidar_prim_exists"]
        and result["render_product_count"] > 0
        and result["timeline_playing"]
        else "V015_2_HEADLESS_RUNTIME_INSPECTION_FAIL"
    )
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result))
    if result["status"].endswith("FAIL"):
        raise SystemExit(1)


await main()
