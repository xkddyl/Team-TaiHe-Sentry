"""Independent cached-stage gravity experiment. Existing GUI stage stays attached."""
import json,hashlib
from pathlib import Path
from pxr import Usd,UsdGeom,UsdPhysics,UsdUtils,Gf
import omni.usd,omni.timeline
from omni.physx import get_physx_interface,get_physx_simulation_interface
out=Path(__file__).parent
context=omni.usd.get_context()
original=context.get_stage()
assert omni.timeline.get_timeline_interface().is_stopped()
assert not get_physx_interface().is_running()
before={l.identifier:hashlib.sha256(l.ExportToString().encode()).hexdigest() for l in original.GetUsedLayers()}
backup=out/'private_layers'
backup.mkdir(exist_ok=False)
for i,l in enumerate(original.GetUsedLayers()):
 if l.dirty:
  assert l.Export(str(backup/f'layer_{i}.usda'))
protocol={'scope':'isolated passive cube free fall, no GUI stage switch','gravity':9.81,'mass_kg':[1,2],'dt_s':[1/60,1/120],'duration_s':0.5,'initial_height_m':2,'initial_velocity':'default zero','acceptance_position_error_m':0.05,'acceptance_velocity_error_m_s':0.02,'contact':'absent','sample':'after simulate and fetch_results','solver':'PhysX','limitations':['no friction/contact/torque validation','one run per mass and step']}
(out/'protocol.json').write_text(json.dumps(protocol,indent=2))
simulation=get_physx_simulation_interface()
records=[]
for mass in protocol['mass_kg']:
 for dt in protocol['dt_s']:
  stage=Usd.Stage.CreateInMemory()
  UsdGeom.SetStageMetersPerUnit(stage,1)
  UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
  scene=UsdPhysics.Scene.Define(stage,'/Physics')
  scene.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1))
  scene.CreateGravityMagnitudeAttr(9.81)
  cube=UsdGeom.Cube.Define(stage,'/Cube')
  cube.CreateSizeAttr(.1)
  cube.AddTranslateOp().Set(Gf.Vec3d(0,0,2))
  body=UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
  UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
  UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(mass)
  cache=UsdUtils.StageCache.Get(); sid=cache.Insert(stage)
  try:
   simulation.attach_stage(sid.ToLongInt())
   for i in range(round(.5/dt)):
    simulation.simulate(dt,i*dt)
    simulation.fetch_results()
    z=UsdGeom.Xformable(cube).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()[2]
    velocity=body.GetVelocityAttr().Get()
    records.append({'mass':mass,'dt':dt,'time':(i+1)*dt,'z':z,'vz':float(velocity[2])})
  finally:
   simulation.detach_stage()
   cache.Erase(sid)
(out/'physical.json').write_text(json.dumps(records,indent=2))
after={l.identifier:hashlib.sha256(l.ExportToString().encode()).hexdigest() for l in original.GetUsedLayers()}
receipt={'original_stage_same':context.get_stage()==original,'original_content_same':before==after,'timeline_stopped':omni.timeline.get_timeline_interface().is_stopped(),'physx_stopped':not get_physx_interface().is_running(),'records':len(records)}
(out/'protection.json').write_text(json.dumps(receipt,indent=2))
print(receipt)
assert all(receipt[k] for k in receipt if k!='records')
