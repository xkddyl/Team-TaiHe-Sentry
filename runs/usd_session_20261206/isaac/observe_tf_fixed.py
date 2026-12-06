import json, os, time
import omni.usd, omni.timeline, omni.kit.app
from pxr import UsdGeom
assert os.getpid()==61938
stage=omni.usd.get_context().get_stage()
assert '/fusion_portable_tf_fixed/' in stage.GetRootLayer().identifier
app=omni.kit.app.get_app(); timeline=omni.timeline.get_timeline_interface()
assert timeline.is_stopped()
drives=[]; node_types=[]
for prim in stage.TraverseAll():
 for attr in prim.GetAttributes():
  if 'targetVelocity' in attr.GetName():
   assert float(attr.Get() or 0)==0, str(prim.GetPath())
   drives.append(str(prim.GetPath()))
  if attr.GetName()=='node:type':
   typ=str(attr.Get()); node_types.append(typ)
   assert not any(x in typ.lower() for x in ('subscribe','controller','scriptnode')),typ
base=stage.GetPrimAtPath('/Sentry/Geometry/base_link')
def position():
 if not base: return None
 return list(UsdGeom.Xformable(base).ComputeLocalToWorldTransform(0).ExtractTranslation())
previous={"end":timeline.get_end_time(),"looping":timeline.is_looping()}
timeline.set_end_time(60.0)
timeline.set_looping(False)
for _ in range(3): await app.next_update_async()
records=[]; started=time.monotonic()
try:
 timeline.play()
 while time.monotonic()-started < 30:
  await app.next_update_async()
  if not records or time.monotonic()-records[-1]['wall']>.5:
   records.append({'wall':time.monotonic(),'sim':timeline.get_current_time(),'base_position':position()})
finally:
 timeline.stop()
 for _ in range(3): await app.next_update_async()
 timeline.set_end_time(previous["end"])
 timeline.set_looping(previous["looping"])
print(json.dumps({'pid':os.getpid(),'stage':stage.GetRootLayer().identifier,'zero_velocity_targets':len(drives),'node_types':sorted(set(node_types)),'samples':records,'observation_timeline':{'end':60,'looping':False},'restored_timeline':previous,'elapsed_wall_s':time.monotonic()-started,'timeline_stopped':timeline.is_stopped(),'scope':'Static simulation with existing zero targets; no control publisher; not physical stop evidence'}))
