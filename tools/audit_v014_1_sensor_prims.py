"""Read sensor authoring parameters without modifying the active Stage."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path

import omni.usd


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v014_1_fusion/SENSOR_PRIM_AUDIT.json"
ROOTS = {
    "camera": "/Sentry/Geometry/base_link/yaw1_Link/pitch_Link/camera_link",
    "lidar": "/Sentry/Geometry/base_link/yaw1_Link/MID360_Mount/mid360_link",
}


def plain(value):
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    if hasattr(value, "tolist"):
        return plain(value.tolist())
    if isinstance(value, (list, tuple)):
        return [plain(item) for item in value]
    if isinstance(value, dict):
        return {str(key): plain(item) for key, item in value.items()}
    return repr(value)


async def main():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active USD stage")
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-SENSOR-PRIM-AUDIT-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "stage": omni.usd.get_context().get_stage_url(),
        "sensor_roots": {},
    }
    for role, root_path in ROOTS.items():
        root = stage.GetPrimAtPath(root_path)
        rows = {}
        if root and root.IsValid():
            for prim in [root, *root.GetChildren()]:
                attrs = {}
                for attr in prim.GetAttributes():
                    name = attr.GetName()
                    if any(
                        token in name.lower()
                        for token in (
                            "sensor",
                            "scan",
                            "sample",
                            "tick",
                            "fov",
                            "range",
                            "resolution",
                            "focal",
                            "aperture",
                            "writer",
                            "render",
                            "lidar",
                            "omni:",
                        )
                    ):
                        try:
                            attrs[name] = plain(attr.Get())
                        except Exception as exc:
                            attrs[name] = f"<error: {exc}>"
                rows[str(prim.GetPath())] = {
                    "type": prim.GetTypeName(),
                    "active": bool(prim.IsActive()),
                    "attributes": attrs,
                }
        result["sensor_roots"][role] = rows
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


await main()
