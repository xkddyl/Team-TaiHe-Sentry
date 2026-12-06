"""Passive teaching bodies in isolated cached stages, SI units."""
import json,hashlib,math,os
from pathlib import Path
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,UsdUtils,Gf,PhysxSchema
import omni.usd,omni.timeline
from omni.physx import get_physx_interface,get_physx_simulation_interface
out=Path(__file__).parent
context=omni.usd.get_context();original=context.get_stage()
assert omni.timeline.get_timeline_interface().is_stopped()
assert not get_physx_interface().is_running()
def fingerprint():
 return {l.identifier:hashlib.sha256(l.ExportToString().encode()).hexdigest() for l in original.GetUsedLayers()}
before=fingerprint()
cases=[]
for kind in ['fall','translation','rotation','friction_static','friction_dynamic','contact']:
 for dt in [1/60,1/120]:
  for repeat in [0,1]:
   cases.append(dict(kind=kind,dt=dt,repeat=repeat,mass=1.,duration=1.,side=.2,
                     force=1. if kind=='friction_static' else 8. if kind=='friction_dynamic' else 2.,
                     torque=.02,mu=.4))
cases += [{**c,'mass':2.} for c in cases if c['kind']=='translation']
protocol={'force_mode':'force','cases':cases,'sampling':'after simulate/fetch_results; USD angular velocity deg/s converted to rad/s','thresholds':{'free_position_m':.1,'free_velocity_m_s':.02,'rotation_rad_s':.03,'static_travel_m':.02,'friction_accel_m_s2':1.,'contact_final_height_error_m':.03,'contact_final_speed_m_s':.1,'repeat_max_difference':1e-5},'limits':['no contact force accuracy claim','contact detected from gap and velocity only','independent reinitialization, same solver and hardware'],'initial':'zero default velocity; contact drop z=.5; sliding z=.1; free bodies z=2','gravity':9.81,'inertia_kg_m2':1*.2**2/6}
(out/'protocol.json').write_text(json.dumps(protocol,indent=2))
records=out/'samples.jsonl'
simulation=get_physx_simulation_interface()
with records.open('x') as stream:
 for case in cases:
  kind=case['kind'];dt=case['dt']
  stage=Usd.Stage.CreateInMemory();UsdGeom.SetStageMetersPerUnit(stage,1);UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
  scene=UsdPhysics.Scene.Define(stage,'/Physics')
  scene.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1));scene.CreateGravityMagnitudeAttr(0 if kind in ('translation','rotation') else 9.81)
  cube=UsdGeom.Cube.Define(stage,'/Body');cube.CreateSizeAttr(.2)
  cube.AddTranslateOp().Set(Gf.Vec3d(0,0,.1 if kind.startswith('friction') else .5 if kind=='contact' else 2))
  body=UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim());UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
  mass=UsdPhysics.MassAPI.Apply(cube.GetPrim());mass.CreateMassAttr(case['mass']);mass.CreateDiagonalInertiaAttr(Gf.Vec3f(case['mass']*.2**2/6))
  phys=PhysxSchema.PhysxRigidBodyAPI.Apply(cube.GetPrim());phys.CreateLinearDampingAttr(0);phys.CreateAngularDampingAttr(0)
  force=PhysxSchema.PhysxForceAPI.Apply(cube.GetPrim())
  force.CreateModeAttr(PhysxSchema.Tokens.force)
  force.CreateWorldFrameEnabledAttr(True)
  force.CreateForceAttr(Gf.Vec3f(case['force'] if kind in ('translation','friction_static','friction_dynamic') else 0,0,0))
  force.CreateTorqueAttr(Gf.Vec3f(0,0,.02 if kind=='rotation' else 0))
  if kind.startswith('friction') or kind=='contact':
   floor=UsdGeom.Cube.Define(stage,'/Floor');floor.CreateSizeAttr(1)
   floor.AddScaleOp().Set(Gf.Vec3f(20,20,.2));floor.AddTranslateOp().Set(Gf.Vec3d(0,0,-.5))
   # Scale then translate gives floor top at z=0.
   UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
   material=UsdShade.Material.Define(stage,'/Material');mat=UsdPhysics.MaterialAPI.Apply(material.GetPrim())
   mat.CreateStaticFrictionAttr(.4);mat.CreateDynamicFrictionAttr(.4);mat.CreateRestitutionAttr(0)
   for prim in (cube.GetPrim(),floor.GetPrim()):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material,materialPurpose='physics')
  cache=UsdUtils.StageCache.Get();sid=cache.Insert(stage)
  try:
   simulation.attach_stage(sid.ToLongInt())
   for index in range(round(1/dt)):
    simulation.simulate(dt,index*dt);simulation.fetch_results()
    p=UsdGeom.Xformable(cube).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
    v=body.GetVelocityAttr().Get();w=body.GetAngularVelocityAttr().Get()
    stream.write(json.dumps({**case,'time':(index+1)*dt,'position':list(p),'velocity':list(v),'angular_rad_s':[x*math.pi/180 for x in w]})+'\n')
   stream.flush()
  finally:
   simulation.detach_stage();cache.Erase(sid)
receipt={'pid':os.getpid(),'stage_same':context.get_stage()==original,'layer_content_same':fingerprint()==before,'timeline_stopped':omni.timeline.get_timeline_interface().is_stopped(),'physx_stopped':not get_physx_interface().is_running()}
(out/'protection.json').write_text(json.dumps(receipt,indent=2));print(receipt)
assert all(receipt[k] for k in receipt if k!='pid')
