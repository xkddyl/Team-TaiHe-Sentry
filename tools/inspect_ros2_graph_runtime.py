"""Report authored and enabled state of the active-stage ROS 2 graphs."""

from __future__ import annotations

import json
from pathlib import Path

import omni.timeline
import omni.usd
from pxr import Usd


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/ros2_runtime/GRAPH_STATE.json"


stage = omni.usd.get_context().get_stage()
if stage is None:
    raise RuntimeError("No active Stage")
graphs = []
for prim in stage.Traverse():
    if prim.GetTypeName() != "OmniGraph":
        continue
    nodes = []
    for child in Usd.PrimRange(prim):
        if child.GetTypeName() != "OmniGraphNode":
            continue
        node_type = child.GetAttribute("node:type")
        topic = child.GetAttribute("inputs:topicName")
        nodes.append(
            {
                "path": str(child.GetPath()),
                "active": bool(child.IsActive()),
                "node_type": node_type.Get() if node_type else None,
                "topic": topic.Get() if topic else None,
            }
        )
    graphs.append(
        {
            "path": str(prim.GetPath()),
            "active": bool(prim.IsActive()),
            "nodes": nodes,
        }
    )
result = {
    "stage": omni.usd.get_context().get_stage_url(),
    "timeline_playing": bool(
        omni.timeline.get_timeline_interface().is_playing()
    ),
    "graphs": graphs,
}
OUTPUT.parent.mkdir(parents=True, exist_ok=True)
OUTPUT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
print(json.dumps(result))
