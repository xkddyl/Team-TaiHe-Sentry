"""Frame the V015.2 robot in the interactive Isaac viewport for inspection."""

import isaacsim.core.experimental.utils.app as app_utils
from isaacsim.core.rendering_manager import ViewportManager
from omni.kit.viewport.utility import get_active_viewport


viewport = get_active_viewport()
if viewport is None:
    raise RuntimeError("No active Isaac viewport")
ViewportManager.set_camera_view(
    viewport.camera_path,
    eye=[2.2, -4.4, 1.8],
    target=[4.75, -2.3, 0.35],
)
await app_utils.update_app_async(steps=30)
print(
    {
        "status": "V015_2_GUI_CAMERA_FRAME_SET",
        "camera": str(viewport.camera_path),
        "eye": [2.2, -4.4, 1.8],
        "target": [4.75, -2.3, 0.35],
    }
)
