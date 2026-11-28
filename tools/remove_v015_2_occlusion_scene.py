"""Remove the session-layer-only physical occlusion validation geometry."""

import json

import omni.usd
from pxr import Sdf, Usd


stage = omni.usd.get_context().get_stage()
if stage is None:
    raise RuntimeError("No active stage")
path = "/World/V0152OcclusionTest"
with Usd.EditContext(stage, stage.GetSessionLayer()):
    stage.RemovePrim(Sdf.Path(path))
print(json.dumps({"status": "V015_2_OCCLUSION_SCENE_REMOVED", "path": path}))
