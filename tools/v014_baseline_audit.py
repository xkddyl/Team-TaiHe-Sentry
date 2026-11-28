"""Capture the live V014 articulation baseline without modifying the Stage."""

from __future__ import annotations

import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
SCENE = Path(CONFIG["scene"])
OUTPUT = ROOT / "runs/v014_baseline"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def vec(value) -> list[float]:
    return [float(value[0]), float(value[1]), float(value[2])]


def quat_wxyz(value) -> list[float]:
    imaginary = value.GetImaginary()
    return [
        float(value.GetReal()),
        float(imaginary[0]),
        float(imaginary[1]),
        float(imaginary[2]),
    ]


def matrix_list(matrix) -> list[list[float]]:
    return [
        [float(matrix.GetRow(row)[column]) for column in range(4)]
        for row in range(4)
    ]


def joint_record(stage, cache, name: str):
    prim = stage.GetPrimAtPath(f"/Sentry/Physics/{name}")
    joint = UsdPhysics.Joint(prim)
    body0 = str(joint.GetBody0Rel().GetTargets()[0])
    body1 = str(joint.GetBody1Rel().GetTargets()[0])
    body_world = {
        body0: cache.GetLocalToWorldTransform(stage.GetPrimAtPath(body0)),
        body1: cache.GetLocalToWorldTransform(stage.GetPrimAtPath(body1)),
    }
    axis_name = str(prim.GetAttribute("physics:axis").Get())
    axis_basis = {
        "X": Gf.Vec3d(1, 0, 0),
        "Y": Gf.Vec3d(0, 1, 0),
        "Z": Gf.Vec3d(0, 0, 1),
    }[axis_name]
    anchors = []
    axes = []
    for suffix, body in (("0", body0), ("1", body1)):
        position = Gf.Vec3d(
            prim.GetAttribute(f"physics:localPos{suffix}").Get()
        )
        rotation = Gf.Rotation(
            Gf.Quatd(
                prim.GetAttribute(f"physics:localRot{suffix}").Get()
            )
        )
        anchors.append(body_world[body].Transform(position))
        axes.append(
            body_world[body]
            .TransformDir(rotation.TransformDir(axis_basis))
            .GetNormalized()
        )
    relative = body_world[body0].GetInverse() * body_world[body1]
    child_rotation = Gf.Rotation(
        Gf.Quatd(
            body_world[body1].ExtractRotationQuat()
        )
    )
    axis_child = child_rotation.GetInverse().TransformDir(axes[0])
    return {
        "name": name,
        "prim": str(prim.GetPath()),
        "type": str(prim.GetAttribute("physics:jointEnabled").Get()),
        "body0": body0,
        "body1": body1,
        "physics_axis": axis_name,
        "local_pos0": vec(prim.GetAttribute("physics:localPos0").Get()),
        "local_pos1": vec(prim.GetAttribute("physics:localPos1").Get()),
        "local_rot0_wxyz": quat_wxyz(
            prim.GetAttribute("physics:localRot0").Get()
        ),
        "local_rot1_wxyz": quat_wxyz(
            prim.GetAttribute("physics:localRot1").Get()
        ),
        "anchor0_world_m": vec(anchors[0]),
        "anchor1_world_m": vec(anchors[1]),
        "anchor_separation_m": float((anchors[0] - anchors[1]).GetLength()),
        "axis_world_body0": vec(axes[0]),
        "axis_world_body1": vec(axes[1]),
        "axis_abs_dot": float(abs(Gf.Dot(axes[0], axes[1]))),
        "body1_relative_to_body0": matrix_list(relative),
        "axis_in_child_frame_at_zero": vec(axis_child.GetNormalized()),
    }


async def main():
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager

    OUTPUT.mkdir(parents=True, exist_ok=True)
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    context = omni.usd.get_context()
    stage = context.get_stage()
    if not stage or Path(context.get_stage_url()).resolve() != SCENE.resolve():
        raise RuntimeError("V014 must be the active Stage")
    if sha256(SCENE) != CONFIG["scene_sha256"]:
        raise RuntimeError("V014 scene hash mismatch")
    if SimulationManager.get_active_physics_engine() != "physx":
        SimulationManager.switch_physics_engine("physx")
    SimulationManager.setup_simulation(dt=1 / 480, device="cpu")
    timeline.play()
    await app_utils.update_app_async(steps=12)
    SimulationManager.initialize_physics()
    for _ in range(120):
        await app_utils.update_app_async(steps=1)
    art = Articulation(CONFIG["base_link"])
    dof_names = [str(name) for name in art.dof_names]
    links = [str(path) for path in art.link_paths[0]]
    q = art.get_dof_positions().numpy()[0].astype(float)
    dq = art.get_dof_velocities().numpy()[0].astype(float)
    link_transforms = (
        art._physics_articulation_view.get_link_transforms().numpy()[0]
    )
    timeline.stop()
    await app_utils.update_app_async(steps=30)

    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    joints = [
        joint_record(stage, cache, name)
        for name in CONFIG["active_joint_names"]
    ]
    expected = set(CONFIG["active_joint_names"])
    checks = {
        "ten_active_dofs": len(dof_names) == 10,
        "active_joint_names_match": set(dof_names) == expected,
        "eleven_articulation_links": len(links) == 11,
        "all_joint_anchors_within_0p5mm": all(
            row["anchor_separation_m"] <= 0.0005 for row in joints
        ),
        "all_joint_axes_frames_consistent": all(
            row["axis_abs_dot"] >= 0.999 for row in joints
        ),
        "timeline_stopped_after_audit": not timeline.is_playing(),
    }
    pose_rows = []
    for index, link in enumerate(links):
        row = link_transforms[index]
        position = row[:3]
        orientation_xyzw = row[3:7]
        orientation = [
            float(orientation_xyzw[3]),
            float(orientation_xyzw[0]),
            float(orientation_xyzw[1]),
            float(orientation_xyzw[2]),
        ]
        pose_rows.append(
            {
                "link": link,
                "position_world_m": [float(value) for value in position],
                "orientation_wxyz": orientation,
            }
        )
    result = {
        "status": (
            "V014_ARTICULATION_BASELINE_PASS"
            if all(checks.values())
            else "V014_ARTICULATION_BASELINE_FAIL"
        ),
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "scene": str(SCENE),
        "scene_sha256": sha256(SCENE),
        "dof_names_in_runtime_order": dof_names,
        "dof_positions_rad_or_m": q.tolist(),
        "dof_velocities": dq.tolist(),
        "link_paths_in_runtime_order": links,
        "link_poses_world_at_stop": pose_rows,
        "joints": joints,
        "checks": checks,
        "scope": "Read-only audit; no Stage layer was saved.",
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


await main()
