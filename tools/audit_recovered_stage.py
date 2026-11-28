"""Audit the active recovered stage geometry and robot/field presence."""

from __future__ import annotations

import json
from pathlib import Path

import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/remote_recovery/STAGE_AUDIT.json"


async def main():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active stage")
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    bbox_cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.proxy],
    )
    paths = {
        "base_link": "/Sentry/Geometry/base_link",
        "camera_optical": (
            "/Sentry/Geometry/base_link/yaw1_Link/pitch_Link/"
            "camera_link/camera_optical"
        ),
        "lidar": (
            "/Sentry/Geometry/base_link/yaw1_Link/MID360_Mount/"
            "mid360_link/MID360_RTX"
        ),
        "field_root": "/World/Field3V3",
        "official_field": "/World/Field3V3",
    }
    transforms = {}
    for name, path in paths.items():
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            transforms[name] = {"path": path, "present": False}
            continue
        matrix = cache.GetLocalToWorldTransform(prim)
        transforms[name] = {
            "path": path,
            "present": True,
            "translation": list(matrix.ExtractTranslation()),
        }
    field_prims = [
        prim
        for prim in stage.Traverse()
        if str(prim.GetPath()).startswith("/World/Field3V3")
    ]
    field_collisions = [
        prim for prim in field_prims if prim.HasAPI(UsdPhysics.CollisionAPI)
    ]
    field_bbox = bbox_cache.ComputeWorldBound(
        stage.GetPrimAtPath("/World/Field3V3")
    ).ComputeAlignedRange()
    robot_prims = [
        prim
        for prim in stage.Traverse()
        if str(prim.GetPath()).startswith("/Sentry")
    ]
    result = {
        "schema": "TAIHE-SENTRY-RECOVERED-STAGE-AUDIT-001",
        "stage": omni.usd.get_context().get_stage_url(),
        "transforms": transforms,
        "robot_prim_count": len(robot_prims),
        "field_prim_count": len(field_prims),
        "field_collision_count": len(field_collisions),
        "field_world_bbox": {
            "empty": bool(field_bbox.IsEmpty()),
            "min": list(field_bbox.GetMin()),
            "max": list(field_bbox.GetMax()),
            "size": list(field_bbox.GetSize()),
        },
    }
    result["status"] = (
        "PASS"
        if len(robot_prims) > 0
        and len(field_prims) > 0
        and len(field_collisions) >= 8
        and not field_bbox.IsEmpty()
        and -0.5
        < float(transforms["base_link"].get("translation", [0.0, 0.0, -999])[2])
        < 2.0
        else "FAIL"
    )
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result, allow_nan=False))
    if result["status"] != "PASS":
        raise SystemExit(1)


await main()
