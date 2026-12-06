import json, os
import omni.usd, omni.timeline
from isaacsim.core.experimental.utils import stage as stage_utils
ctx=omni.usd.get_context()
t=omni.timeline.get_timeline_interface()
assert os.getpid()==30940 and t.is_stopped()
assert ctx.get_stage().GetRootLayer().identifier=='anon:0x7e9fe40015c0:World0.usd', 'Scene changed since user authorization'
entry='/home/xkddyl/RoboMaster/Taihe-sentry/sentry/runs/usd_session_20261206/assets/fusion_portable_final/assets/1b3a7f2516f131ff890a04b5d2230fe50ce67f0909d12020df2df4b02d9d3e75/Sentry_V015_3_RMUL2027_3V3.usda'
opened=await stage_utils.open_stage_async(entry)
stage=ctx.get_stage()
attrs=[]
for prim in stage.TraverseAll():
 for attr in prim.GetAttributes():
  name=attr.GetName()
  if any(x in name.lower() for x in ('targetvelocity','targetposition','script','node:type','topicname')):
   attrs.append({'prim':str(prim.GetPath()),'attribute':name,'value':str(attr.Get())})
print(json.dumps({'opened':bool(opened),'pid':os.getpid(),'root':stage.GetRootLayer().identifier,'prims':len(list(stage.TraverseAll())),'stopped':t.is_stopped(),'composition_errors':[str(x) for x in stage.GetCompositionErrors()],'inspection':attrs}))
