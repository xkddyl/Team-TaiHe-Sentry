"""Switch the main Isaac viewport to the real industrial camera Prim."""

from __future__ import annotations

import json
from pathlib import Path

import omni.usd
from pxr import Sdf
from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/perception_view"
CAMERA = "/Sentry/Geometry/base_link/yaw1_Link/pitch_Link/camera_link/camera_optical"


async def main():
    import isaacsim.core.experimental.utils.app as app_utils

    stage = omni.usd.get_context().get_stage()
    if stage is None or not stage.GetPrimAtPath(CAMERA):
        raise RuntimeError("V015 industrial camera Prim is unavailable")
    viewport = get_active_viewport()
    viewport.camera_path = Sdf.Path(CAMERA)
    await app_utils.update_app_async(steps=20)
    OUTPUT.mkdir(parents=True, exist_ok=True)
    screenshot = OUTPUT / "GIMBAL_CAMERA_VIEW.png"
    await capture_viewport_to_file(
        viewport, file_path=str(screenshot), is_hdr=False
    ).wait_for_result()
    result = {
        "status": "V015_GIMBAL_CAMERA_VIEW_PASS",
        "camera_path": CAMERA,
        "screenshot": str(screenshot),
        "stage": omni.usd.get_context().get_stage_url(),
    }
    (OUTPUT / "CAMERA_VIEW_RESULT.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result))


await main()

