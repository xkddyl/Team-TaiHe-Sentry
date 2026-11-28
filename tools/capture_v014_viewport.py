"""Capture the current V014 Isaac Sim viewport."""

from pathlib import Path

import omni.usd
import isaacsim.core.experimental.utils.app as app_utils
from isaacsim.core.rendering_manager import ViewportManager
from omni.kit.viewport.utility import (
    capture_viewport_to_file,
    get_active_viewport,
)


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
OUTPUT = ROOT / "runs/v014_3v3/ISAAC_V014_2_FINAL.png"
OUTPUT.parent.mkdir(parents=True, exist_ok=True)
stage = omni.usd.get_context().get_stage()
if not stage or not str(omni.usd.get_context().get_stage_url()).endswith(
    "Sentry_V014_2_RMUL2027_3V3.usda"
):
    raise RuntimeError("V014 3V3 must be active")
ViewportManager.set_resolution((1280, 720))
ViewportManager.set_camera_view(
    "/OmniverseKit_Persp",
    eye=[8.8, -10.5, 7.2],
    target=[-0.6, 0.6, 0.25],
)
await app_utils.update_app_async(steps=12)
await capture_viewport_to_file(
    get_active_viewport(), file_path=str(OUTPUT), is_hdr=False
).wait_for_result()
print(OUTPUT)
