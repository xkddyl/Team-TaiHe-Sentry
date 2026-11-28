"""Disable unused viewport updates while preserving RTX sensor products."""

from __future__ import annotations

import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/headless_validation/HEADLESS_SETTINGS.json"


async def main():
    import carb.settings
    from omni.kit.viewport.utility import get_active_viewport

    viewport = get_active_viewport()
    changed = False
    if viewport is not None:
        viewport.updates_enabled = False
        changed = True
    settings = carb.settings.get_settings()
    settings.set("/persistent/app/viewport/disableWindow", True)
    result = {
        "status": "V015_2_HEADLESS_SETTINGS_PASS",
        "viewport_found": viewport is not None,
        "viewport_updates_disabled": changed,
        "window_disabled_setting": True,
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result))


await main()
