"""Restore the V015 field overview camera."""

from __future__ import annotations

import json
from pathlib import Path

from isaacsim.core.rendering_manager import ViewportManager


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/perception_view/RESTORE_RESULT.json"


async def main():
    import isaacsim.core.experimental.utils.app as app_utils

    ViewportManager.set_camera_view(
        "/OmniverseKit_Persp",
        eye=[8.8, -10.5, 7.2],
        target=[-0.6, 0.6, 0.25],
    )
    await app_utils.update_app_async(steps=20)
    result = {"status": "V015_GLOBAL_VIEW_RESTORED"}
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result))


await main()

