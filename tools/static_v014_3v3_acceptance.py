"""Validate the integrated robot on the RMUL 2027 3V3 field."""

from __future__ import annotations

import asyncio
import hashlib
import json
import math
from pathlib import Path

import omni.timeline
import omni.usd
from omni.physx import get_physx_simulation_interface
from pxr import Gf, PhysicsSchemaTools, UsdGeom, UsdPhysics, UsdUtils


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
SCENE = Path(CONFIG["scene"])
OUTPUT = ROOT / "runs/v014_3v3_static"
WHEEL_SENSORS = {
    side: (
        f"{CONFIG['base_link']}/steer_{side}_Link/wheel_{side}_Link/"
        "SPFI_EngineeringCollision/ContactSensor"
    )
    for side in ("fl", "fr", "rl", "rr")
}


def quaternion_to_rpy(quat):
    w, x, y, z = (float(value) for value in quat)
    roll = math.atan2(
        2.0 * (w * x + y * z),
        1.0 - 2.0 * (x * x + y * y),
    )
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )
    return [roll, pitch, yaw]


def rotate_vector(quat, vector):
    w, x, y, z = (float(value) for value in quat)
    vx, vy, vz = (float(value) for value in vector)
    # q * v * conjugate(q), for a pure-vector quaternion.
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return [
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    ]


def chassis_tilt(quat):
    # The physics-facing base frame has local -Y aligned with world +Z in the
    # verified zero pose. Raw XYZ Euler roll therefore contains the CAD/frame
    # rotation, not physical chassis inclination.
    up = rotate_vector(quat, (0.0, -1.0, 0.0))
    return math.acos(max(-1.0, min(1.0, up[2]))), up


def jsonable(value):
    if isinstance(value, dict):
        return {str(key): jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(item) for item in value]
    if hasattr(value, "tolist"):
        return jsonable(value.tolist())
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    return repr(value)


async def main():
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.rendering_manager import ViewportManager
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.sensors.experimental.physics import ContactSensor
    from omni.kit.viewport.utility import (
        capture_viewport_to_file,
        get_active_viewport,
    )

    OUTPUT.mkdir(parents=True, exist_ok=True)
    context = omni.usd.get_context()
    stage = context.get_stage()
    timeline = omni.timeline.get_timeline_interface()
    if not stage or Path(context.get_stage_url()).resolve() != SCENE.resolve():
        raise RuntimeError("integrated 3V3 stage is not active")
    scene_hash = hashlib.sha256(SCENE.read_bytes()).hexdigest()
    if scene_hash != CONFIG["scene_sha256"]:
        raise RuntimeError("active scene hash differs from contract")
    if not timeline.is_playing():
        raise RuntimeError("static validation requires the timeline to be playing")

    collision_prims = [
        prim
        for prim in stage.Traverse()
        if prim.HasAPI(UsdPhysics.CollisionAPI)
    ]
    field_colliders = [
        prim
        for prim in collision_prims
        if str(prim.GetPath()).startswith("/World/Field3V3/")
    ]
    test_ground = stage.GetPrimAtPath("/World/TestGround")
    test_field = stage.GetPrimAtPath("/World/TestField")
    physics_scenes = [
        prim for prim in stage.Traverse() if prim.GetTypeName() == "PhysicsScene"
    ]

    art = Articulation(CONFIG["base_link"])
    native = get_physx_simulation_interface()
    stage_id = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
    body_ids = [
        PhysicsSchemaTools.sdfPathToInt(CONFIG["base_link"]),
        *[
            PhysicsSchemaTools.sdfPathToInt(
                f"{CONFIG['base_link']}/steer_{side}_Link/"
                f"wheel_{side}_Link"
            )
            for side in ("fl", "fr", "rl", "rr")
        ],
    ]
    sensors = {
        side: ContactSensor(path) for side, path in WHEEL_SENSORS.items()
    }
    for _ in range(12):
        await app_utils.update_app_async(steps=1)

    samples = []
    contact_errors = {}
    contact_positive_counts = {side: 0 for side in WHEEL_SENSORS}
    start_wall = asyncio.get_running_loop().time()
    start_steps = int(SimulationManager.get_num_physics_steps())
    while asyncio.get_running_loop().time() - start_wall < 10.0:
        for body_id in body_ids:
            native.wake_up(stage_id, body_id)
        await app_utils.update_app_async(steps=1)
        positions, orientations = art.get_world_poses()
        position = positions.numpy()[0].astype(float).tolist()
        orientation = orientations.numpy()[0].astype(float).tolist()
        dof_positions = art.get_dof_positions().numpy()[0].astype(float)
        contacts = {}
        for side, sensor in sensors.items():
            try:
                reading = jsonable(sensor.get_data())
                contacts[side] = reading
                raw = json.dumps(reading, sort_keys=True).lower()
                if (
                    '"in_contact": true' in raw
                    or '"contact_count": 0' not in raw
                    and (
                        '"contact_count": 1' in raw
                        or '"contact_count": 2' in raw
                        or '"contact_count": 3' in raw
                        or '"contact_count": 4' in raw
                    )
                ):
                    contact_positive_counts[side] += 1
            except Exception as exc:
                contact_errors[side] = repr(exc)
        samples.append(
            {
                "simulation_time_s": float(
                    SimulationManager.get_simulation_time()
                ),
                "physics_steps": int(
                    SimulationManager.get_num_physics_steps() - start_steps
                ),
                "position_m": position,
                "orientation_wxyz": orientation,
                "cad_frame_rpy_rad": quaternion_to_rpy(orientation),
                "chassis_up_world": chassis_tilt(orientation)[1],
                "chassis_tilt_rad": chassis_tilt(orientation)[0],
                "joint_positions_rad": dof_positions.tolist(),
                "contacts": contacts,
            }
        )
        await asyncio.sleep(0.05)

    ViewportManager.set_resolution((1440, 900))
    ViewportManager.set_camera_view(
        "/OmniverseKit_Persp",
        eye=[6.6, -4.6, 2.4],
        target=[4.6, -2.3, 0.25],
    )
    await app_utils.update_app_async(steps=12)
    screenshot = OUTPUT / "STATIC_FIELD_SIDE.png"
    await capture_viewport_to_file(
        get_active_viewport(), file_path=str(screenshot), is_hdr=False
    ).wait_for_result()

    xyz = [sample["position_m"] for sample in samples]
    z_values = [position[2] for position in xyz]
    max_planar_drift = max(
        math.hypot(
            position[0] - xyz[0][0],
            position[1] - xyz[0][1],
        )
        for position in xyz
    )
    max_chassis_tilt = max(sample["chassis_tilt_rad"] for sample in samples)
    joint_values = [
        value for sample in samples for value in sample["joint_positions_rad"]
    ]
    checks = {
        "single_physics_scene": len(physics_scenes) == 1,
        "field_has_eight_colliders": len(field_colliders) == 8,
        "test_ground_inactive": bool(test_ground and not test_ground.IsActive()),
        "test_grid_inactive": bool(test_field and not test_field.IsActive()),
        "ten_active_joints": len(art.dof_names) == 10,
        "finite_feedback": all(math.isfinite(value) for value in joint_values),
        "height_within_field_envelope": (
            0.16 < min(z_values) and max(z_values) < 0.30
        ),
        "vertical_span_below_10mm": max(z_values) - min(z_values) < 0.010,
        "planar_drift_below_20mm": max_planar_drift < 0.020,
        "chassis_tilt_below_five_degrees": (
            max_chassis_tilt < math.radians(5.0)
        ),
        "all_four_wheels_report_contact": all(
            count > 0 for count in contact_positive_counts.values()
        ),
        "contact_sensor_errors_empty": not contact_errors,
        "screenshot_written": screenshot.is_file()
        and screenshot.stat().st_size > 0,
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-STATIC-001",
        "status": (
            "V014_2_STATIC_CONTACT_PASS"
            if all(checks.values())
            else "V014_2_STATIC_CONTACT_FAIL"
        ),
        "scene": str(SCENE),
        "scene_sha256": scene_hash,
        "physics_scenes": [str(prim.GetPath()) for prim in physics_scenes],
        "field_collider_paths": [
            str(prim.GetPath()) for prim in field_colliders
        ],
        "sample_count": len(samples),
        "physics_steps_observed": (
            samples[-1]["physics_steps"] if samples else 0
        ),
        "contact_positive_counts": contact_positive_counts,
        "contact_errors": contact_errors,
        "position_min_m": [min(v[i] for v in xyz) for i in range(3)],
        "position_max_m": [max(v[i] for v in xyz) for i in range(3)],
        "max_planar_drift_m": max_planar_drift,
        "max_chassis_tilt_rad": max_chassis_tilt,
        "cad_frame_rpy_note": (
            "Raw XYZ Euler includes the verified CAD body frame rotation; "
            "chassis tilt is measured from the physics base-frame local -Y "
            "up axis instead."
        ),
        "checks": checks,
        "screenshot": str(screenshot),
        "samples": samples,
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps({key: value for key, value in result.items() if key != "samples"}))


await main()
