"""Inspect the live OpenCalib stage and project the active board into the camera."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom


ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2_OPENCALIB.json").read_text(
        encoding="utf-8"
    )
)
OUTPUT = ROOT / "runs/opencalib_scene/RUNTIME_OBSERVABILITY.json"
CAMERA_PATH = (
    "/Sentry/Geometry/base_link/yaw1_Link/pitch_Link/"
    "camera_link/camera_optical"
)
LIDAR_PATH = (
    "/Sentry/Geometry/base_link/yaw1_Link/MID360_Mount/mid360_link"
)


def matrix_rows(matrix):
    return [[float(value) for value in row] for row in matrix]


def xform_matrix(cache, stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"missing prim: {path}")
    return cache.GetLocalToWorldTransform(prim)


def camera_axes(cache, stage):
    matrix = xform_matrix(cache, stage, CAMERA_PATH)
    right = matrix.TransformDir(Gf.Vec3d(1.0, 0.0, 0.0)).GetNormalized()
    up = matrix.TransformDir(Gf.Vec3d(0.0, 1.0, 0.0)).GetNormalized()
    optical_z = matrix.TransformDir(Gf.Vec3d(0.0, 0.0, -1.0)).GetNormalized()
    return matrix.ExtractTranslation(), right, up, optical_z


def project(world, eye, right, up, forward, k, width, height):
    delta = np.asarray(world, dtype=float) - np.asarray(eye, dtype=float)
    x = float(np.dot(delta, right))
    y = float(np.dot(delta, -np.asarray(up, dtype=float)))
    z = float(np.dot(delta, forward))
    if z <= 1.0e-9:
        return {"camera_xyz": [x, y, z], "inside_image": False, "pixel": None}
    fx, _, cx, _, fy, cy, _, _, _ = k
    u = fx * x / z + cx
    v = fy * y / z + cy
    return {
        "camera_xyz": [x, y, z],
        "pixel": [float(u), float(v)],
        "inside_image": bool(0 <= u < width and 0 <= v < height),
    }


def main():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active Stage")
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    active_boards = []
    for board_id, path in CONFIG["boards"].items():
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid() and prim.IsActive():
            active_boards.append((board_id, path, prim))
    if len(active_boards) != 1:
        raise RuntimeError(f"expected one active board, got {len(active_boards)}")
    board_id, board_path, board_prim = active_boards[0]

    eye, right, up, forward = camera_axes(cache, stage)
    k = [
        1100.275297150387,
        0.0,
        720.0,
        0.0,
        1100.275297150387,
        540.0,
        0.0,
        0.0,
        1.0,
    ]
    board_mesh_path = (
        stage.GetPrimAtPath(board_path + "/Slider").GetPath()
        if stage.GetPrimAtPath(board_path + "/Slider")
        and stage.GetPrimAtPath(board_path + "/Slider").IsValid()
        else stage.GetPrimAtPath(board_path).GetPath()
    )
    board_matrix = xform_matrix(cache, stage, str(board_mesh_path))
    board_eye = board_matrix.ExtractTranslation()
    corners = []
    for y, z in ((-0.45, -0.5), (0.45, -0.5), (0.45, 0.5), (-0.45, 0.5)):
        local = Gf.Vec3d(0.015, y, z)
        world = board_matrix.Transform(local)
        corners.append(
            {
                "world_m": [float(world[0]), float(world[1]), float(world[2])],
                **project(world, eye, right, up, forward, k, 1440, 1080),
            }
        )
    center_world = board_matrix.Transform(Gf.Vec3d(0.015, 0.0, 0.0))
    center = {
        "world_m": [
            float(center_world[0]),
            float(center_world[1]),
            float(center_world[2]),
        ],
        **project(center_world, eye, right, up, forward, k, 1440, 1080),
    }

    mesh_prims = []
    for prim in Usd.PrimRange(board_prim):
        if prim.GetTypeName() != "Mesh":
            continue
        imageable = UsdGeom.Imageable(prim)
        mesh_prims.append(
            {
                "path": str(prim.GetPath()),
                "visibility": imageable.ComputeVisibility(),
                "purpose": imageable.ComputePurpose(),
                "extent": [
                    [float(value) for value in row]
                    for row in UsdGeom.Boundable(prim).GetExtentAttr().Get()
                ]
                if UsdGeom.Boundable(prim).GetExtentAttr().HasAuthoredValue()
                else None,
            }
        )

    lidar_matrix = xform_matrix(cache, stage, LIDAR_PATH)
    result = {
        "stage": omni.usd.get_context().get_stage_url(),
        "timeline_playing": bool(
            omni.timeline.get_timeline_interface().is_playing()
        ),
        "active_board": board_id,
        "board_path": board_path,
        "board_world_matrix": matrix_rows(board_matrix),
        "board_world_eye_m": [float(board_eye[i]) for i in range(3)],
        "board_printed_center": center,
        "board_corners": corners,
        "camera": {
            "path": CAMERA_PATH,
            "eye_m": [float(eye[i]) for i in range(3)],
            "right_world": [float(right[i]) for i in range(3)],
            "up_world": [float(up[i]) for i in range(3)],
            "forward_world": [float(forward[i]) for i in range(3)],
        },
        "lidar": {
            "path": LIDAR_PATH,
            "world_matrix": matrix_rows(lidar_matrix),
        },
        "board_meshes": mesh_prims,
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result))


main()
