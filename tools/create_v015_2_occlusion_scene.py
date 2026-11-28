"""Create a known foreground/background occluder pair in the session layer."""

from __future__ import annotations

import json
import os
from pathlib import Path

import numpy as np
import omni.replicator.core as rep
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


ROOT = Path(__file__).resolve().parents[1]
VARIANT_FILE = ROOT / "runs/occlusion_independent/VARIANT.json"
VARIANT = (
    json.loads(VARIANT_FILE.read_text(encoding="utf-8"))
    if VARIANT_FILE.is_file()
    else {}
)
OUTPUT_ROOT = Path(
    os.environ.get(
        "SENTRY_OCCLUSION_ROOT",
        (
            VARIANT_FILE.parent / VARIANT.get("output_subdir", ".")
            if VARIANT
            else ROOT / "runs/occlusion"
        ),
    )
).resolve()
OUTPUT = OUTPUT_ROOT / "SCENE.json"
CAMERA = (
    "/Sentry/Geometry/base_link/yaw1_Link/pitch_Link/"
    "camera_link/camera_optical"
)
ROOT_PATH = "/World/V0152OcclusionTest"


def matrix_to_list(matrix):
    return [
        [float(matrix[r][c]) for c in range(4)]
        for r in range(4)
    ]


async def main():
    import isaacsim.core.experimental.utils.app as app_utils

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active stage")
    camera_prim = stage.GetPrimAtPath(CAMERA)
    if not camera_prim or not camera_prim.IsValid():
        raise RuntimeError("industrial camera prim is missing")
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    camera_matrix = cache.GetLocalToWorldTransform(camera_prim)
    world = np.asarray(camera_matrix, dtype=float)
    # USD cameras look along local -Z. The pair is placed in camera coordinates
    # and transformed independently from the fusion implementation.
    session = stage.GetSessionLayer()
    with Usd.EditContext(stage, session):
        if stage.GetPrimAtPath(ROOT_PATH):
            stage.RemovePrim(Sdf.Path(ROOT_PATH))
        root = UsdGeom.Xform.Define(stage, ROOT_PATH)
        UsdGeom.Xformable(root).MakeMatrixXform().Set(camera_matrix)
        objects = {}
        for name, distance, sx, sy, color in (
            # Use an off-axis partial occluder so both camera-visible
            # background and camera-occluded background rays exist in one
            # independent RTX depth frame.
            (
                "foreground",
                float(
                    os.environ.get(
                        "SENTRY_OCCLUDER_DISTANCE_M",
                        VARIANT.get("occluder_distance_m", 0.35),
                    )
                ),
                float(
                    os.environ.get(
                        "SENTRY_OCCLUDER_WIDTH_M",
                        VARIANT.get("occluder_width_m", 0.30),
                    )
                ),
                float(
                    os.environ.get(
                        "SENTRY_OCCLUDER_HEIGHT_M",
                        VARIANT.get("occluder_height_m", 0.20),
                    )
                ),
                (0.85, 0.08, 0.06),
            ),
            (
                "background",
                float(
                    os.environ.get(
                        "SENTRY_BACKGROUND_DISTANCE_M",
                        VARIANT.get("background_distance_m", 2.35),
                    )
                ),
                3.50,
                2.80,
                (0.18, 0.55, 0.18),
            ),
        ):
            path = f"{ROOT_PATH}/{name}"
            cube = UsdGeom.Cube.Define(stage, path)
            cube.CreateSizeAttr(1.0)
            xformable = UsdGeom.Xformable(cube)
            xformable.AddTranslateOp().Set(
                Gf.Vec3d(
                    float(
                        os.environ.get(
                            "SENTRY_OCCLUDER_X_M",
                            VARIANT.get("occluder_x_m", 0.08),
                        )
                    )
                    if name == "foreground"
                    else 0.0,
                    float(
                        os.environ.get(
                            "SENTRY_OCCLUDER_Y_M",
                            VARIANT.get("occluder_y_m", -0.02),
                        )
                    )
                    if name == "foreground"
                    else 0.0,
                    -distance,
                )
            )
            xformable.AddScaleOp().Set(Gf.Vec3f(sx, sy, 0.03))
            UsdGeom.Gprim(cube).CreateDisplayColorAttr(
                [Gf.Vec3f(*color)]
            )
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
            objects[name] = {
                "path": path,
                "distance_from_camera_m": distance,
                "camera_local_size_m": [sx, sy, 0.03],
                "camera_local_translation_m": [
                    float(
                        os.environ.get(
                            "SENTRY_OCCLUDER_X_M",
                            VARIANT.get("occluder_x_m", 0.08),
                        )
                    )
                    if name == "foreground"
                    else 0.0,
                    float(
                        os.environ.get(
                            "SENTRY_OCCLUDER_Y_M",
                            VARIANT.get("occluder_y_m", -0.02),
                        )
                    )
                    if name == "foreground"
                    else 0.0,
                    -distance,
                ],
            }
    await app_utils.update_app_async(steps=60)
    updated_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    for row in objects.values():
        row["world_matrix"] = matrix_to_list(
            updated_cache.GetLocalToWorldTransform(
                stage.GetPrimAtPath(row["path"])
            )
        )
    candidates = [
        prim
        for prim in stage.Traverse()
        if str(prim.GetTypeName()) == "RenderProduct"
        and (
            "camera_sensor_" in str(prim.GetPath())
            or str(prim.GetPath()).endswith("/Replicator_01")
        )
    ]
    if not candidates:
        raise RuntimeError("camera RenderProduct is missing")
    render_product = max(candidates, key=lambda prim: str(prim.GetPath()))
    depth_annotator = rep.AnnotatorRegistry.get_annotator(
        "distance_to_image_plane"
    )
    rgb_annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    depth_annotator.attach([str(render_product.GetPath())])
    rgb_annotator.attach([str(render_product.GetPath())])
    depth = None
    rgb = None
    try:
        for _ in range(180):
            await app_utils.update_app_async(steps=1)
            depth_data = depth_annotator.get_data()
            rgb_data = rgb_annotator.get_data()
            candidate_depth = np.asarray(depth_data, dtype=np.float32)
            candidate_rgb = np.asarray(rgb_data, dtype=np.uint8)
            if candidate_depth.ndim == 3 and candidate_depth.shape[-1] == 1:
                candidate_depth = candidate_depth[..., 0]
            if (
                candidate_depth.shape == (1080, 1440)
                and candidate_rgb.shape == (1080, 1440, 4)
                and candidate_depth.size
                and candidate_rgb.size
            ):
                depth = candidate_depth
                rgb = candidate_rgb
                break
    finally:
        depth_annotator.detach()
        rgb_annotator.detach()
    if depth is None or rgb is None:
        raise RuntimeError("camera annotators did not produce a frame")
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    np.save(OUTPUT.parent / "camera_depth_m.npy", depth)
    np.save(OUTPUT.parent / "camera_rgb.npy", rgb)
    timeline = omni.timeline.get_timeline_interface()
    finite_depth = np.isfinite(depth)
    if not finite_depth.any():
        raise RuntimeError("independent depth contains no finite samples")
    payload = {
        "schema": "S-ROS-FUSION-01-V015-3-OCCLUSION-SCENE-001",
        "status": "V015_2_OCCLUSION_SCENE_READY",
        "timeline_playing": bool(timeline.is_playing()),
        "camera_path": CAMERA,
        "camera_world_matrix": matrix_to_list(camera_matrix),
        "camera_forward_world": (world[:3, :3] @ np.array([0.0, 0.0, -1.0])).tolist(),
        "objects": objects,
        "render_product": str(render_product.GetPath()),
        "depth_shape": list(depth.shape),
        "depth_min_m": float(np.min(depth[finite_depth])),
        "depth_max_m": float(np.max(depth[finite_depth])),
        "depth_finite_count": int(finite_depth.sum()),
        "depth_encoding": "float32 distance_to_image_plane",
    }
    OUTPUT.write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(payload))


await main()
