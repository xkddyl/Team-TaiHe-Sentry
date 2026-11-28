"""Inspect visual mesh ownership under the active robot links."""

import json

import omni.usd
from pxr import Usd


stage = omni.usd.get_context().get_stage()
links = (
    "base_link",
    "steer_fl_Link",
    "steer_fr_Link",
    "steer_rl_Link",
    "steer_rr_Link",
    "wheel_fl_Link",
    "wheel_fr_Link",
    "wheel_rl_Link",
    "wheel_rr_Link",
    "yaw1_Link",
    "pitch_Link",
)
payload = {}
for link in links:
    root = f"/Sentry/Geometry/base_link/{link}"
    prim = stage.GetPrimAtPath(root)
    descendants = []
    if prim and prim.IsValid():
        for child in Usd.PrimRange(prim):
            if child.GetTypeName() == "Mesh":
                descendants.append(
                    {
                        "path": str(child.GetPath()),
                        "active": bool(child.IsActive()),
                        "bounds": str(
                            child.GetAttribute("extent").Get()
                            if child.GetAttribute("extent")
                            else None
                        ),
                    }
                )
    payload[link] = {
        "exists": bool(prim and prim.IsValid()),
        "meshes": descendants,
    }
print(json.dumps(payload))
