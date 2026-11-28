"""Capture independent RTX depth from the existing camera RenderProduct."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import omni.replicator.core as rep
import omni.timeline
import omni.usd


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/occlusion"


async def main():
    import isaacsim.core.experimental.utils.app as app_utils

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active stage")
    if not omni.timeline.get_timeline_interface().is_playing():
        raise RuntimeError("timeline must be playing")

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
    render_product = max(
        candidates,
        key=lambda prim: str(prim.GetPath()),
    )
    depth_annotator = rep.AnnotatorRegistry.get_annotator(
        "distance_to_image_plane"
    )
    depth_annotator.attach([str(render_product.GetPath())])
    depth = None
    try:
        for _ in range(180):
            await app_utils.update_app_async(steps=1)
            data = depth_annotator.get_data()
            if data is not None and np.asarray(data).size:
                array = np.asarray(data, dtype=np.float32)
                if array.ndim == 3 and array.shape[-1] == 1:
                    array = array[..., 0]
                if array.shape == (1080, 1440):
                    depth = array
                    break
        if depth is None:
            raise RuntimeError("depth annotator produced no 1440x1080 frame")
    finally:
        depth_annotator.detach()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    np.save(OUTPUT / "camera_depth_m.npy", depth)
    finite = np.isfinite(depth)
    if not finite.any():
        raise RuntimeError("depth frame contains no finite samples")
    payload = {
        "schema": "S-ROS-FUSION-01-V015-3-CAMERA-DEPTH-002",
        "status": "V015_2_CAMERA_DEPTH_CAPTURE_PASS",
        "render_product": str(render_product.GetPath()),
        "depth_shape": list(depth.shape),
        "finite_count": int(finite.sum()),
        "minimum_m": float(np.min(depth[finite])),
        "maximum_m": float(np.max(depth[finite])),
        "encoding": "distance_to_image_plane_m",
    }
    (OUTPUT / "CAMERA_DEPTH.json").write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(payload))


await main()
