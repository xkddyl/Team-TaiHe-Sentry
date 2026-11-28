"""Capture an independent RTX camera depth reference for occlusion tests."""

from __future__ import annotations

import json
import os
from pathlib import Path

import numpy as np
import omni.timeline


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
OUTPUT = OUTPUT_ROOT / "camera_depth.json"
CAMERA = (
    "/Sentry/Geometry/base_link/yaw1_Link/pitch_Link/"
    "camera_link/camera_optical"
)


async def main():
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.sensors.experimental.rtx import CameraSensor

    if not omni.timeline.get_timeline_interface().is_playing():
        raise RuntimeError("camera must be running")
    sensor = CameraSensor(
        CAMERA,
        resolution=(1080, 1440),
        annotators=["distance_to_image_plane"],
    )
    depth = None
    info = {}
    for _ in range(240):
        await app_utils.update_app_async(steps=1)
        try:
            data, info = sensor.get_data("distance_to_image_plane")
            if data is not None and info.get("buffer_size", 0) > 0:
                depth = data.numpy().reshape(1080, 1440)
                break
        except Exception:
            continue
    if depth is None:
        raise RuntimeError("no camera depth frame")
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    np.save(OUTPUT.parent / "camera_depth_reference.npy", depth)
    payload = {
        "schema": "S-ROS-FUSION-01-V015-3-CAMERA-DEPTH-001",
        "status": "V015_2_CAMERA_DEPTH_CAPTURE_PASS",
        "camera_path": CAMERA,
        "simulation_time_s": float(SimulationManager.get_simulation_time()),
        "shape": list(depth.shape),
        "minimum_m": float(np.nanmin(depth)),
        "maximum_m": float(np.nanmax(depth)),
        "finite_count": int(np.isfinite(depth).sum()),
        "encoding": "distance_to_image_plane_m",
        "annotator_info": {
            key: value
            for key, value in info.items()
            if isinstance(value, (str, int, float, bool))
        },
    }
    OUTPUT.write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(payload))


await main()
