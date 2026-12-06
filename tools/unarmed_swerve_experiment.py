"""Isolated PhysX laboratory fixture; never connects to Sentry command topics."""
from pathlib import Path
import hashlib
import json
import math
import time
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def original_snapshot(stage):
    """Require a file-backed root and clean sublayers before switching scenes."""
    root, session = stage.GetRootLayer(), stage.GetSessionLayer()
    layers = stage.GetLayerStack()
    if not root.realPath or root.anonymous:
        raise RuntimeError('Original stage must have a file-backed root')
    if len(layers) < 2 or [x.identifier for x in layers[:2]] != [session.identifier, root.identifier]:
        raise RuntimeError('Original stage has unsupported root/session ordering')
    if any(layer.dirty for layer in layers[2:]):
        raise RuntimeError('Original stage has dirty sublayers; save them before switching')
    return root.realPath, [(layer.identifier, layer.ExportToString()) for layer in layers]


async def restore_original(ctx, timeline, app, output, result, original_path, original_layers, original_timing, event, stream):
    """A failed diagnostic write must never bypass stop or restoration."""
    def failed(label, exc):
        result['execution'] = 'FAIL'
        result['errors'].append(f'{label}: {type(exc).__name__}: {exc}')
    def attempt(label, action):
        try:
            action()
        except Exception as exc:
            failed(label, exc)
    attempt('before stop event', lambda: event('before_timeline_stop'))
    attempt('pre-restore receipt', lambda: (output/'PRE_RESTORE.json').write_text(json.dumps(result,indent=2)+'\n'))
    try:
        timeline.stop()
        for _ in range(3):
            await app.next_update_async()
        result['fixture_timeline_stopped'] = timeline.is_stopped()
        if not result['fixture_timeline_stopped']:
            raise RuntimeError('Fixture timeline did not stop')
    except Exception as exc:
        failed('timeline stop', exc)
    attempt('close samples', stream.close)
    attempt('before reopen event', lambda: event('before_original_reopen'))
    result['original_stage_restored'] = False
    result['original_layer_content_unchanged'] = False
    result['original_root_session_content_unchanged'] = False
    result['original_all_layers_content_unchanged'] = False
    try:
        ok, message = await ctx.open_stage_async(original_path)
        result['restore_message'] = message
        if not ok:
            raise RuntimeError(f'Original stage reopen failed: {message}')
        restored = ctx.get_stage()
        # Let Kit finish stage-open callbacks before restoring unsaved edits.
        for _ in range(10):
            await app.next_update_async()
        timeline.set_start_time(original_timing[0]); timeline.set_end_time(original_timing[1]); timeline.set_looping(original_timing[2])
        if not restored.GetSessionLayer().ImportFromString(original_layers[0][1]):
            raise RuntimeError('Session layer restoration rejected')
        if not restored.GetRootLayer().ImportFromString(original_layers[1][1]):
            raise RuntimeError('Root layer restoration rejected')
        for _ in range(10):
            await app.next_update_async()
        result['original_stage_restored'] = restored.GetRootLayer().realPath == original_path
        result['original_layer_content_unchanged'] = (restored.GetSessionLayer().ExportToString() == original_layers[0][1] and restored.GetRootLayer().ExportToString() == original_layers[1][1])
        result['original_root_session_content_unchanged'] = result['original_layer_content_unchanged']
        expected_hashes = {identifier: hashlib.sha256(text.encode()).hexdigest() for identifier, text in original_layers}
        actual_layers = restored.GetLayerStack()
        # Session layer identifiers change on reopen; compare its saved identity
        # positionally, while requiring every root/sublayer identity to match.
        actual_hashes = {(original_layers[0][0] if index == 0 else layer.identifier): hashlib.sha256(layer.ExportToString().encode()).hexdigest()
                         for index, layer in enumerate(actual_layers)}
        result['original_layer_sha256'] = expected_hashes
        result['restored_layer_sha256'] = actual_hashes
        result['original_all_layers_content_unchanged'] = (len(actual_layers) == len(original_layers) and actual_hashes == expected_hashes)
        if not result['original_stage_restored'] or not result['original_all_layers_content_unchanged']:
            raise RuntimeError('Original stage verification failed')
    except Exception as exc:
        failed('original stage restoration', exc)
    attempt('after reopen event', lambda: event('after_original_reopen'))
    attempt('execution receipt', lambda: (output/'EXECUTION.json').write_text(json.dumps(result,indent=2)+'\n'))


def fixture_geometry(config):
    g = config['geometry']
    points = [(g['half_length_m'], g['half_width_m']), (g['half_length_m'], -g['half_width_m']),
              (-g['half_length_m'], g['half_width_m']), (-g['half_length_m'], -g['half_width_m'])]
    return {'wheels': [dict(side=side, center_control=[x,y,0], pivot_control=[x,y,0],
        steer_axis_control=[0,0,1], wheel_axis_control=[0,1,0], radius_m=g['radius_m'],
        lower_rad=-math.pi, upper_rad=math.pi, max_wheel_rate_rad_s=10,
        wheel_joint_to_wheel_ratio=1, motor_gear_ratio=None) for side,(x,y) in zip(['fl','fr','rl','rr'],points)]}


def independent_forward(q, rates, geometry):
    # Closed-form symmetric-layout oracle; independent of production least squares.
    p=np.array([w['center_control'][:2] for w in geometry['wheels']])
    r=np.array([w['radius_m'] for w in geometry['wheels']])
    u=r*rates*np.cos(q); v=r*rates*np.sin(q)
    return np.array([u.mean(),v.mean(),np.sum(-p[:,1]*u+p[:,0]*v)/np.sum(p*p)])


def make_stage(config, *, structural_only=False, ground_collider="plane"):
    from pxr import Usd, UsdGeom, UsdPhysics, Gf, Sdf
    if not structural_only:
        from pxr import PhysxSchema
    stage=Usd.Stage.CreateInMemory('unarmed_swerve_fixture.usda')
    stage.SetStartTimeCode(0); stage.SetEndTimeCode(36000); stage.SetTimeCodesPerSecond(60)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stage,1)
    world=UsdGeom.Xform.Define(stage,'/Lab'); stage.SetDefaultPrim(world.GetPrim())
    scene=UsdPhysics.Scene.Define(stage,'/Lab/Physics')
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1)); scene.CreateGravityMagnitudeAttr(9.81)
    if not structural_only:
        api=PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim());api.CreateTimeStepsPerSecondAttr(config['physics']['steps_per_second'])
        api.CreateEnableGPUDynamicsAttr(False)
    from pxr import UsdShade
    material=UsdPhysics.MaterialAPI.Apply(UsdShade.Material.Define(stage,'/Lab/ContactMaterial').GetPrim())
    for name in ['StaticFriction','DynamicFriction','Restitution']:
        key={'StaticFriction':'static_friction','DynamicFriction':'dynamic_friction','Restitution':'restitution'}[name]
        getattr(material,'Create'+name+'Attr')(config['physics'][key])
    from pxr import UsdShade
    def body(path,position,scale=None,mass=None,wheel=False,collision=True):
        prim=UsdGeom.Xform.Define(stage,path).GetPrim()
        UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(*position))
        if wheel:
            shape=UsdGeom.Cylinder.Define(stage,path+'/Shape'); shape.CreateAxisAttr('Y');shape.CreateRadiusAttr(config['geometry']['radius_m']);shape.CreateHeightAttr(config['geometry']['wheel_width_m'])
        else:
            shape=UsdGeom.Cube.Define(stage,path+'/Shape');shape.CreateSizeAttr(1)
        if scale:shape.AddScaleOp().Set(Gf.Vec3f(*scale))
        shape.CreateDisplayColorAttr([Gf.Vec3f(.2,.5,.8) if mass else Gf.Vec3f(.5,.5,.5)])
        if collision:
            UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
            UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(UsdShade.Material(material.GetPrim()),materialPurpose='physics')
        if mass:
            UsdPhysics.RigidBodyAPI.Apply(prim); ma=UsdPhysics.MassAPI.Apply(prim);ma.CreateMassAttr(mass)
            if wheel:
                r=config['geometry']['radius_m'];width=config['geometry']['wheel_width_m'];inertia=[mass*(3*r*r+width*width)/12,mass*r*r/2,mass*(3*r*r+width*width)/12]
            else:
                a,b,c=scale;inertia=[mass*(b*b+c*c)/12,mass*(a*a+c*c)/12,mass*(a*a+b*b)/12]
            ma.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia));ma.CreateCenterOfMassAttr(Gf.Vec3f(0))
        return prim
    if ground_collider not in {'plane', 'box'}:
        raise ValueError('ground_collider must be plane or box')
    body('/Lab/Ground',[0,0,-.05],[20,20,.1],collision=ground_collider=='box')
    if ground_collider=='plane':
        # Explicit z=0 support surface avoids the measured box-contact sinking.
        # The visual box is retained; collider material and physical inputs are unchanged.
        ground=UsdGeom.Plane.Define(stage,'/Lab/GroundPlane')
        ground.CreateAxisAttr('Z');ground.CreatePurposeAttr('guide')
        UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(ground.GetPrim()).Bind(UsdShade.Material(material.GetPrim()),materialPurpose='physics')
    g=config['geometry'];base=body('/Lab/Chassis',[0,0,.24],[.5,.4,.08],g['chassis_mass_kg'])
    UsdPhysics.ArticulationRootAPI.Apply(base)
    if not structural_only:
        pa=PhysxSchema.PhysxArticulationAPI.Apply(base);pa.CreateEnabledSelfCollisionsAttr(False)
        pa.CreateSolverPositionIterationCountAttr(16);pa.CreateSolverVelocityIterationCountAttr(4)
    geom=fixture_geometry(config)
    for w in geom['wheels']:
        side=w['side'];x,y,_=w['center_control']; pos=[x,y,g['radius_m']+.002]
        carrier=body('/Lab/carrier_'+side,pos,[.04,.04,.04],g['carrier_mass_kg'],collision=False)
        wheel=body('/Lab/wheel_'+side,pos,mass=g['wheel_mass_kg'],wheel=True)
        for kind,a,b,axis,offset in [('steer',base,carrier,'Z',[x,y,pos[2]-.24]),('wheel',carrier,wheel,'Y',[0,0,0])]:
            j=UsdPhysics.RevoluteJoint.Define(stage,'/Lab/Joints/'+kind+'_'+side)
            j.CreateBody0Rel().SetTargets([a.GetPath()]);j.CreateBody1Rel().SetTargets([b.GetPath()]);j.CreateAxisAttr(axis)
            j.CreateLocalPos0Attr(Gf.Vec3f(*offset));j.CreateLocalPos1Attr(Gf.Vec3f(0))
            j.CreateLocalRot0Attr(Gf.Quatf(1));j.CreateLocalRot1Attr(Gf.Quatf(1))
            if kind=='steer':j.CreateLowerLimitAttr(-180);j.CreateUpperLimitAttr(180)
            drive=UsdPhysics.DriveAPI.Apply(j.GetPrim(),'angular')
            drive.CreateTypeAttr('force');drive.CreateTargetPositionAttr(0);drive.CreateTargetVelocityAttr(0)
            drive.CreateStiffnessAttr(config['physics']['steer_stiffness'] if kind=='steer' else 0)
            drive.CreateDampingAttr(config['physics']['steer_damping'] if kind=='steer' else config['physics']['wheel_damping'])
            drive.CreateMaxForceAttr(config['physics']['max_joint_effort_nm'])
    from pxr import UsdLux
    UsdLux.DomeLight.Define(stage,'/Lab/Light').CreateIntensityAttr(1000)
    return stage


async def run(output, repetitions=None, smoke=False, ground_collider="plane"):
    import sys, traceback
    import omni.usd, omni.timeline, omni.kit.app
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager
    sys.path.insert(0,str(ROOT))
    from tools.swerve_kinematics import SwerveKinematics
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    config=json.loads((ROOT/'config/unarmed_swerve_experiment.json').read_text())
    (output/'PROTOCOL.json').write_text(json.dumps(config,indent=2)+'\n')
    ctx=omni.usd.get_context();original=ctx.get_stage();timeline=omni.timeline.get_timeline_interface();app=omni.kit.app.get_app()
    if not timeline.is_stopped():raise RuntimeError('Existing stage must be stopped')
    for p in original.TraverseAll():
        for a in p.GetAttributes():
            if 'targetVelocity' in a.GetName() and a.Get() is not None and float(a.Get())!=0:raise RuntimeError('Existing nonzero drive target')
    original_path,original_layers=original_snapshot(original)
    for i,(identifier,text) in enumerate(original_layers):(output/f'original_layer_{i}.usda').write_text(text)
    (output/'original_layers.json').write_text(json.dumps([x[0] for x in original_layers],indent=2))
    original=None
    original_timing=(timeline.get_start_time(),timeline.get_end_time(),timeline.is_looping())
    stage=make_stage(config,ground_collider=ground_collider);stage.GetRootLayer().Export(str(output/'fixture.usda'));stage=None
    result={'scope':config['scope'],'input_source':config['input_source'],'phases':[],'errors':[], 'ground_collider':ground_collider, 'source_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    art=None; rows=[]; zero=None; started_wall=time.monotonic()
    def event(name):
        with (output/'events.jsonl').open('a') as f:f.write(json.dumps({'event':name,'wall':time.monotonic()})+'\n')
    stream=(output/'samples.jsonl').open('x')
    geometry=fixture_geometry(config); kin=SwerveKinematics(geometry)
    try:
        ok,message=await ctx.open_stage_async(str(output/'fixture.usda'))
        if not ok:raise RuntimeError(message)
        event('fixture_opened')
        timeline.set_looping(False);timeline.set_end_time(600);timeline.play()
        for _ in range(12):await app.next_update_async()
        art=Articulation('/Lab/Chassis');names=list(art.dof_names)
        si=[names.index('steer_'+w['side']) for w in geometry['wheels']];wi=[names.index('wheel_'+w['side']) for w in geometry['wheels']]
        zero=np.zeros((1,len(names)),np.float32)
        result['dof_names']=names
        result['link_paths']=art.link_paths
        result['actual_masses']=art.get_link_masses().numpy().tolist()
        result['actual_inertias']=art.get_link_inertias().numpy().tolist()
        result['actual_coms']=[x.numpy().tolist() for x in art.get_link_coms()]
        (output/'dof_names.json').write_text(json.dumps(names))
        event('articulation_ready')
        def sample():
            q=art.get_dof_positions().numpy()[0].astype(float);dq=art.get_dof_velocities().numpy()[0].astype(float)
            pos,quat=art.get_world_poses();pos=pos.numpy()[0].astype(float);quat=quat.numpy()[0].astype(float)
            lv,av=art.get_velocities();lv=lv.numpy()[0].astype(float);av=av.numpy()[0].astype(float)
            w,x,y,z=quat;yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
            c,s=math.cos(yaw),math.sin(yaw);body_v=[c*lv[0]+s*lv[1],-s*lv[0]+c*lv[1],av[2]]
            tilt=math.acos(float(np.clip(1-2*(x*x+y*y),-1,1)))
            return dict(sim_s=float(SimulationManager.get_simulation_time()),wall_s=time.monotonic(),q=q.tolist(),dq=dq.tolist(),position=pos.tolist(),quaternion_wxyz=quat.tolist(),body_twist=body_v,world_linear=lv.tolist(),world_angular=av.tolist(),tilt_rad=tilt)
        async def phase(label,command,duration,repeat):
            start=float(SimulationManager.get_simulation_time());last=-1;phase_rows=[]
            while float(SimulationManager.get_simulation_time())-start<duration:
                if time.monotonic()-started_wall>config['protocol']['max_wall_s']:raise TimeoutError('Experiment wall budget')
                row=sample()
                if np.linalg.norm(row['position'][:2])>config['protocol']['max_radius_m']:raise RuntimeError('Fixture containment exceeded')
                q=np.array(row['q']);dq=np.array(row['dq'])
                target=kin.inverse(command,q[si],alignment_gate=True,align_threshold=config['protocol']['alignment_threshold_rad'])
                qp=zero.copy();qv=zero.copy();qp[0,si]=target.steer_rad;qv[0,wi]=target.wheel_rad_s
                art.set_dof_position_targets(qp);art.set_dof_velocity_targets(qv)
                if row['sim_s']>last:
                    row.update(phase=label,repeat=repeat,phase_s=row['sim_s']-start,command=list(command),target_steer=target.steer_rad.tolist(),target_wheel_rate=target.wheel_rad_s.tolist(),forward=kin.forward(q[si],dq[wi])['twist'].tolist(),independent_forward=independent_forward(q[si],dq[wi],geometry).tolist())
                    stream.write(json.dumps(row,allow_nan=False)+'\n');stream.flush();rows.append(row);phase_rows.append(row);last=row['sim_s']
                await app.next_update_async()
            result['phases'].append({'name':label,'repeat':repeat,'sample_count':len(phase_rows),'start_sim_s':start,'end_sim_s':float(SimulationManager.get_simulation_time())})
        await phase('settle',[0,0,0],1,0)
        from pxr import UsdGeom
        fixture_stage=ctx.get_stage()
        (output/'body_transforms_after_settle.json').write_text(json.dumps({str(p.GetPath()):[list(row) for row in UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0)] for p in fixture_stage.Traverse() if p.GetPath().pathString in sum(art.link_paths,[])},indent=2))
        fixture_stage=None
        from isaacsim.core.utils.viewports import set_camera_view
        from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
        set_camera_view(eye=np.array([2.,-3.,2.]),target=np.array([0.,0.,.1]))
        cap=capture_viewport_to_file(get_active_viewport(),file_path=str(output/'fixture_settle.png'))
        await cap.wait_for_result()
        for repeat in range(repetitions or config['protocol']['repetitions']):
            cases=config['cases'][:1] if smoke else config['cases']
            for case in cases:
                if not case.get('no_stop_before'):await phase('stop_before_'+case['name'],[0,0,0],config['protocol']['stop_duration_s'],repeat)
                await phase(case['name'],case['twist'],config['protocol']['phase_duration_s'],repeat)
            await phase('final_stop',[0,0,0],config['protocol']['stop_duration_s'],repeat)
        result['execution']='COMPLETED'
    except Exception:
        result['execution']='FAIL';result['errors'].append(traceback.format_exc())
    finally:
        if art is not None and zero is not None:
            try:
                art.set_dof_velocity_targets(zero)
                stop_start=float(SimulationManager.get_simulation_time());stop_wall=time.monotonic();feedback=[]
                while float(SimulationManager.get_simulation_time())-stop_start<1:
                    if time.monotonic()-stop_wall>30:raise TimeoutError('Shutdown feedback simulation time did not advance')
                    await app.next_update_async();feedback.append(sample())
                result['shutdown_feedback']=feedback
                result['zero_velocity_targets']=True
            except Exception:result['errors'].append('shutdown: '+traceback.format_exc())
        art=None
        result['elapsed_wall_s']=time.monotonic()-started_wall
        await restore_original(ctx, timeline, app, output, result, original_path,
                               original_layers, original_timing, event, stream)
    print(json.dumps({k:v for k,v in result.items() if k not in ['shutdown_feedback','phases']}))
    return result
