"""Read authored drive limits and joint properties from the active V014 stage."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path

import omni.usd
from pxr import PhysxSchema, UsdPhysics


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
OUTPUT = ROOT / "runs/v014_1_drive/AUTHORED_JOINT_LIMITS.json"
JOINTS = (
    "steer_fl_joint",
    "steer_fr_joint",
    "steer_rl_joint",
    "steer_rr_joint",
    "wheel_fl_joint",
    "wheel_fr_joint",
    "wheel_rl_joint",
    "wheel_rr_joint",
    "yaw1_joint",
    "pitch_joint",
)


def attr_value(attr):
    return attr.Get() if attr and attr.IsValid() else None


async def main():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active USD stage")
    rows = {}
    for joint_name in JOINTS:
        path = f"/Sentry/Physics/{joint_name}"
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            rows[joint_name] = {"present": False, "path": path}
            continue
        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        physx_joint = PhysxSchema.PhysxJointAPI(prim)
        rows[joint_name] = {
            "present": True,
            "path": path,
            "drive_api": bool(drive),
            "drive_type": attr_value(drive.GetTypeAttr()) if drive else None,
            "target_velocity": attr_value(
                drive.GetTargetVelocityAttr()
            )
            if drive
            else None,
            "target_position": attr_value(
                drive.GetTargetPositionAttr()
            )
            if drive
            else None,
            "max_force": attr_value(drive.GetMaxForceAttr()) if drive else None,
            "stiffness": attr_value(drive.GetStiffnessAttr()) if drive else None,
            "damping": attr_value(drive.GetDampingAttr()) if drive else None,
            "joint_friction": attr_value(
                physx_joint.GetJointFrictionAttr()
            )
            if physx_joint
            else None,
        }

    masses = {}
    for side in ("fl", "fr", "rl", "rr"):
        path = (
            f"/Sentry/Geometry/base_link/steer_{side}_Link/"
            f"wheel_{side}_Link"
        )
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            mass = UsdPhysics.MassAPI(prim)
            masses[side] = {
                "path": path,
                "mass_kg": attr_value(mass.GetMassAttr())
                if mass
                else None,
            }

    result = {
        "schema": "S-ROS-FUSION-01-V015-3-AUTHORED-JOINT-LIMITS-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "stage": omni.usd.get_context().get_stage_url(),
        "joints": rows,
        "wheel_rigid_bodies": masses,
        "notes": [
            "Runtime articulation limits can supersede authored drive limits.",
            "This read is diagnostic and does not modify the active stage.",
        ],
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


await main()
