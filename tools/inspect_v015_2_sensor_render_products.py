"""Report live Isaac RenderProduct and camera sensor composition."""

from __future__ import annotations

import json

import omni.usd


stage = omni.usd.get_context().get_stage()
if stage is None:
    raise RuntimeError("No active stage")

rows = []
for prim in stage.Traverse():
    type_name = str(prim.GetTypeName())
    path = str(prim.GetPath())
    if "RenderProduct" not in type_name and "/camera" not in path.lower():
        continue
    attributes = {}
    for name in (
        "camera",
        "resolution",
        "omni:sensor:tickRate",
        "omni:sensor:Core:auxOutputLevel",
        "visibility",
    ):
        attribute = prim.GetAttribute(name)
        if attribute and attribute.IsValid():
            value = attribute.Get()
            try:
                attributes[name] = value.tolist()
            except AttributeError:
                attributes[name] = str(value)
    rows.append(
        {
            "path": path,
            "type": type_name,
            "active": bool(prim.IsActive()),
            "attributes": attributes,
            "api_schemas": list(prim.GetAppliedSchemas()),
        }
    )

print(json.dumps({"status": "PASS", "prims": rows}, indent=2, default=str))
