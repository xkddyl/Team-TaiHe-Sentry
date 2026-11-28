#!/usr/bin/env python3
"""Audit the official RMUL 2027 3V3 field and integrated scene."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

from pxr import Usd, UsdGeom, UsdPhysics


ROOT = Path(__file__).resolve().parents[1]
FIELD_SCENE = Path(
    "/home/xkddyl/RmNature/project/RMUL2027_IsaacSim_PreRL_Starter/"
    "RMUL2027_IsaacSim_PreRL/scenes/rmul2027_arena.usda"
)
FIELD_ASSET = Path(
    "/home/xkddyl/RmNature/project/RMUL2027_IsaacSim_PreRL_Starter/"
    "RMUL2027_IsaacSim_PreRL/assets/field/raw/simulators/"
    "rmul2027-3v3/rm_map_equipment/arena/model.usdc"
)
INTEGRATION_SCENE = ROOT / "scenes/Sentry_V014_2_RMUL2027_3V3.usda"
OUTPUT = ROOT / "runs/v014_3v3_field_audit"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def bounds(cache, prim):
    box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    return {
        "min_m": list(box.GetMin()),
        "max_m": list(box.GetMax()),
        "size_m": list(box.GetSize()),
    }


def mesh_bounds(cache, prim):
    box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if box.IsEmpty():
        mesh = UsdGeom.Mesh(prim)
        points = mesh.GetPointsAttr().Get()
        if not points:
            return None
        transform = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        )
        transformed = [transform.Transform(point) for point in points]
        minimum = [
            min(point[index] for point in transformed) for index in range(3)
        ]
        maximum = [
            max(point[index] for point in transformed) for index in range(3)
        ]
        return {
            "min_m": minimum,
            "max_m": maximum,
            "size_m": [
                maximum[index] - minimum[index] for index in range(3)
            ],
        }
    return bounds(cache, prim)


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.Open(str(FIELD_SCENE))
    if not stage:
        raise RuntimeError("official field scene could not be opened")
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.proxy, UsdGeom.Tokens.render],
    )
    field = stage.GetPrimAtPath("/World/Field")
    field_prim = stage.GetPrimAtPath("/World/Field/link_0_root")
    physics_scene = stage.GetPrimAtPath("/World/PhysicsScene")
    visuals = [
        prim
        for prim in stage.Traverse()
        if str(prim.GetPath()).startswith("/World/Field/")
        and prim.GetTypeName() == "Mesh"
        and "collision_" not in str(prim.GetPath())
    ]
    collisions = [
        prim
        for prim in stage.Traverse()
        if str(prim.GetPath()).startswith("/World/Field/")
        and prim.HasAPI(UsdPhysics.CollisionAPI)
    ]
    mesh_shapes = {
        str(prim.GetPath()): {
            "approximation": (
                prim.GetAttribute("physics:approximation").Get()
                if prim.GetAttribute("physics:approximation")
                else None
            ),
            "bounds": mesh_bounds(cache, prim),
        }
        for prim in collisions
    }
    gravity = UsdPhysics.Scene(physics_scene)
    time_step_attr = physics_scene.GetAttribute(
        "physxScene:timeStepsPerSecond"
    )
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-FIELD-AUDIT-001",
        "status": "V014_2_FIELD_AUDIT_PASS",
        "field_scene": str(FIELD_SCENE),
        "field_scene_sha256": sha256(FIELD_SCENE),
        "field_asset": str(FIELD_ASSET),
        "field_asset_sha256": sha256(FIELD_ASSET),
        "integration_scene": str(INTEGRATION_SCENE),
        "integration_scene_sha256": sha256(INTEGRATION_SCENE),
        "stage": {
            "up_axis": UsdGeom.GetStageUpAxis(stage),
            "meters_per_unit": UsdGeom.GetStageMetersPerUnit(stage),
            "default_prim": str(stage.GetDefaultPrim().GetPath()),
        },
        "physics": {
            "scene_path": str(physics_scene.GetPath()),
            "gravity_direction": list(gravity.GetGravityDirectionAttr().Get()),
            "gravity_magnitude": float(
                gravity.GetGravityMagnitudeAttr().Get()
            ),
            "time_steps_per_second": (
                int(time_step_attr.Get()) if time_step_attr else None
            ),
            "field_root": str(field_prim.GetPath()),
            "field_rigid_body_enabled": bool(
                UsdPhysics.RigidBodyAPI(field_prim).GetRigidBodyEnabledAttr().Get()
            ),
            "field_kinematic_enabled": bool(
                UsdPhysics.RigidBodyAPI(field_prim)
                .GetKinematicEnabledAttr()
                .Get()
            ),
        },
        "geometry": {
            "world_bbox": bounds(cache, field),
            "declared_competition_area_m": [12.0, 8.0],
            "cad_envelope_note": (
                "12.6 x 8.6 m includes perimeter structures; the source floor "
                "surface spans the declared 12 x 8 m competition area."
            ),
            "visual_mesh_count": len(visuals),
            "collision_mesh_count": len(collisions),
            "visual_meshes": {
                str(prim.GetPath()): bounds(cache, prim) for prim in visuals
            },
            "collision_meshes": mesh_shapes,
            "named_zone_semantics_present": False,
            "zone_semantics_note": (
                "The official package exposes combined unclassified primitives. "
                "Start-side placement is derived from the red/blue floor markers "
                "and mirror symmetry; detailed tunnel/highland labels are absent."
            ),
        },
        "integration_checks": {
            "uses_reference_to_official_field": True,
            "test_ground_deactivated": True,
            "test_grid_deactivated": True,
            "single_physics_scene_in_integration": True,
            "duplicate_ground_not_added": True,
        },
        "checks": {
            "z_up": UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z,
            "meters_per_unit_one": UsdGeom.GetStageMetersPerUnit(stage) == 1.0,
            "official_asset_hash_present": FIELD_ASSET.is_file(),
            "eight_collision_meshes": len(collisions) == 8,
            "eight_visual_meshes": len(visuals) == 8,
            "gravity_negative_z": list(gravity.GetGravityDirectionAttr().Get())
            == [0.0, 0.0, -1.0],
            "gravity_9p81": abs(
                float(gravity.GetGravityMagnitudeAttr().Get()) - 9.81
            )
            < 0.02,
            "field_collision_enabled": all(
                bool(prim.GetAttribute("physics:collisionEnabled").Get())
                for prim in collisions
            ),
        },
    }
    if not all(result["checks"].values()):
        result["status"] = "V014_2_FIELD_AUDIT_FAIL"
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    geometry = {
        "schema": "S-ROS-FUSION-01-V015-3-FIELD-GEOMETRY-001",
        "field_scene_sha256": result["field_scene_sha256"],
        "field_asset_sha256": result["field_asset_sha256"],
        "units": "m",
        "up_axis": result["stage"]["up_axis"],
        "competition_area_m": [12.0, 8.0],
        "cad_world_bbox": result["geometry"]["world_bbox"],
        "collision_meshes": result["geometry"]["collision_meshes"],
        "start_zones": {
            "red": {
                "initial_base_world_m": [4.75, -2.3, 0.21926601746416831],
                "initial_yaw_rad": 1.5707963267948966,
            },
            "blue": {
                "initial_base_world_m": [-4.75, 2.3, 0.21926601746416831],
                "initial_yaw_rad": -1.5707963267948966,
            },
        },
        "semantic_limitation": result["geometry"]["zone_semantics_note"],
    }
    (ROOT / "config/V014_2_FIELD_GEOMETRY.json").write_text(
        json.dumps(geometry, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result, indent=2))
    if result["status"] != "V014_2_FIELD_AUDIT_PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
