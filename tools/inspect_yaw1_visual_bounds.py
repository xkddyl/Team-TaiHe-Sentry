"""Measure yaw1 visual and collision bounds in the active Isaac stage."""

from __future__ import annotations

import json
from pathlib import Path

import omni.usd
from pxr import Usd, UsdGeom, UsdPhysics


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/rviz_cylinder/YAW1_BOUNDS.json"
ROOT_PATH = "/Sentry/Geometry/base_link/yaw1_Link"


stage = omni.usd.get_context().get_stage()
if stage is None:
    raise RuntimeError("No active Stage")
prim = stage.GetPrimAtPath(ROOT_PATH)
bounds = UsdGeom.BBoxCache(
    Usd.TimeCode.Default(),
    [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
)
rows = []
for child in Usd.PrimRange(prim):
    if child.GetTypeName() not in {"Mesh", "Cube", "Sphere", "Cylinder", "Capsule"}:
        continue
    imageable = UsdGeom.Imageable(child)
    if imageable.ComputePurpose() != UsdGeom.Tokens.default_:
        continue
    box = bounds.ComputeWorldBound(child).ComputeAlignedRange()
    if box.IsEmpty():
        continue
    rows.append(
        {
            "path": str(child.GetPath()),
            "type": child.GetTypeName(),
            "points": (
                int(len(UsdGeom.Mesh(child).GetPointsAttr().Get() or []))
                if child.GetTypeName() == "Mesh"
                else None
            ),
            "faces": (
                int(len(UsdGeom.Mesh(child).GetFaceVertexCountsAttr().Get() or []))
                if child.GetTypeName() == "Mesh"
                else None
            ),
            "collision": bool(
                child.HasAPI(UsdPhysics.CollisionAPI)
                or child.HasAPI(UsdPhysics.MeshCollisionAPI)
            ),
            "min": list(box.GetMin()),
            "max": list(box.GetMax()),
            "size": list(box.GetSize()),
        }
    )
result = {"root": ROOT_PATH, "visual_geometry": rows}
OUTPUT.parent.mkdir(parents=True, exist_ok=True)
OUTPUT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
print(json.dumps(result))
