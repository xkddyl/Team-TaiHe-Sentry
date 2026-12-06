"""Physical path tracking in the existing Isaac instance, isolated from Sentry IO."""
from pathlib import Path
import argparse
import hashlib
import json
import math
import sys
import time
import types
import numpy as np

ROOT=Path(__file__).resolve().parents[1]


def source_module(filename):
    """Kit may cache imports: compile the exact local source and record its digest."""
    path=ROOT/'tools'/filename;source=path.read_text();digest=hashlib.sha256(source.encode()).hexdigest()
    name='_physx_path_'+path.stem+'_'+digest[:12]
    module=types.ModuleType(name);module.__file__=str(path);sys.modules[name]=module
    exec(compile(source,str(path),'exec'),module.__dict__)
    return module,digest


def advance_odometry(pose, body_twist, dt):
    pose=np.asarray(pose,float);v=np.asarray(body_twist,float)
    if pose.shape!=(3,) or v.shape!=(3,) or not np.isfinite(np.r_[pose,v,dt]).all() or dt<0:
        raise ValueError('Invalid measured wheel odometry input')
    yaw=pose[2]+v[2]*dt/2;c,s=math.cos(yaw),math.sin(yaw)
    return pose+dt*np.array([c*v[0]-s*v[1],s*v[0]+c*v[1],v[2]])


def feedback_command(odom, reference_position, reference_velocity, config):
    v=np.asarray(reference_velocity)+config['position_gain']*(np.asarray(reference_position)-odom[:2])
    speed=float(np.linalg.norm(v))
    if speed>config['speed_cap_m_s']:v=v*config['speed_cap_m_s']/speed
    c,s=math.cos(odom[2]),math.sin(odom[2]);yaw=(odom[2]+math.pi)%(2*math.pi)-math.pi
    return np.array([c*v[0]+s*v[1],-s*v[0]+c*v[1],np.clip(-config['yaw_gain']*yaw,-config['yaw_cap_rad_s'],config['yaw_cap_rad_s'])])


def build_course(config,fixture,fixture_config,path,structural_only=False):
    from pxr import UsdGeom,UsdPhysics,UsdShade,Gf
    stage=fixture.make_stage(fixture_config,structural_only=structural_only)
    material=UsdShade.Material(stage.GetPrimAtPath('/Lab/ContactMaterial'))
    for i,(left,bottom,right,top) in enumerate(config['obstacles']):
        box=UsdGeom.Cube.Define(stage,f'/Lab/Obstacles/block_{i}');box.CreateSizeAttr(1)
        box.AddTranslateOp().Set(Gf.Vec3d((left+right)/2,(bottom+top)/2,config['obstacle_height_m']/2))
        box.AddScaleOp().Set(Gf.Vec3f(right-left,top-bottom,config['obstacle_height_m']))
        box.CreateDisplayColorAttr([Gf.Vec3f(.7,.2,.1)])
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(box.GetPrim()).Bind(material,materialPurpose='physics')
    line=UsdGeom.BasisCurves.Define(stage,'/Lab/PlannedPath');line.CreateTypeAttr('linear')
    line.CreateCurveVertexCountsAttr([len(path)]);line.CreatePointsAttr([Gf.Vec3f(x,y,.02) for x,y in path])
    line.CreateWidthsAttr([.025]);line.CreateDisplayColorAttr([Gf.Vec3f(1,.8,.05)])
    if not structural_only:
        from pxr import PhysxSchema
        for prim in stage.Traverse():
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0)
    return stage


async def run(output, config_path=None):
    import os,traceback
    import omni.usd,omni.timeline,omni.kit.app
    from pxr import PhysicsSchemaTools
    from omni.physx import get_physx_simulation_interface
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager
    fixture,fixture_sha=source_module('unarmed_swerve_experiment.py')
    nav,nav_sha=source_module('unarmed_navigation_experiment.py')
    kin_module,kin_sha=source_module('swerve_kinematics.py')
    config=json.loads(Path(config_path or ROOT/'config/physx_path_experiment.json').read_text())
    fixture_config=json.loads((ROOT/config['fixture_config']).read_text())
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    (output/'PROTOCOL.json').write_text(json.dumps(config,indent=2)+'\n')
    (output/'FIXTURE_CONFIG.json').write_text(json.dumps(fixture_config,indent=2)+'\n')
    planning_start=time.perf_counter();path,expanded,discovered=nav.astar(config)
    reference=nav.Reference(path,config['reference_peak_speed_m_s']);trajectory_sha=None
    mode=config.get('reference_mode','independent_minimum_jerk')
    if mode=='global_minimum_jerk':
        trajectory,trajectory_sha=source_module('continuous_trajectory.py')
        reference=trajectory.MinimumJerkTrajectory(path,reference.durations)
        validation=config['reference_validation'];peak=reference.peak_speed()
        stamps=np.linspace(0,reference.knots[-1],validation['geometry_samples'])
        positions=np.array([reference.at(t)[0] for t in stamps]);tube=validation['tube_factor']*peak*(stamps[1]-stamps[0])
        clear=all(nav.clear_segment(a,b,config,tube) for a,b in zip(positions[:-1],positions[1:]))
        (output/'REFERENCE_VALIDATION.json').write_text(json.dumps({'mode':mode,'peak_speed_m_s':peak,'tube_m':tube,'geometry_clear':clear,'jerk_cost':reference.jerk_cost,'constraint_residual':reference.constraint_residual,'stationarity_residual':reference.stationarity_residual},indent=2))
        if not clear or peak>validation['peak_speed_cap_m_s']:raise RuntimeError('Reference rejected before scene change')
        np.savetxt(output/'reference.csv',np.c_[stamps,positions,np.array([reference.derivative(t,1) for t in stamps])],delimiter=',',header='sim_s,x_m,y_m,vx_m_s,vy_m_s')
    elif mode!='independent_minimum_jerk':raise ValueError('Unsupported reference mode')
    duration=float(reference.knots[-1])+config['goal_hold_s']
    if duration+config['settle_s']+config['stop_s']>config['max_sim_s']:raise RuntimeError('Frozen simulation budget insufficient')
    np.savetxt(output/'path.csv',path,delimiter=',',header='x_m,y_m')
    (output/'PLAN.json').write_text(json.dumps({'wall_s':time.perf_counter()-planning_start,'expanded':expanded,'discovered':discovered,'reference_duration_s':float(reference.knots[-1]),'path_length_m':float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum()),'source':'known synthetic static obstacle map; geometric plan only'},indent=2))
    ctx=omni.usd.get_context();timeline=omni.timeline.get_timeline_interface();app=omni.kit.app.get_app();original=ctx.get_stage()
    if not timeline.is_stopped():raise RuntimeError('Existing scene is not stopped')
    for prim in original.TraverseAll():
        for attr in prim.GetAttributes():
            if 'targetVelocity' in attr.GetName() and attr.Get() is not None and float(attr.Get())!=0:raise RuntimeError('Original scene has nonzero velocity target')
    original_path,layers=fixture.original_snapshot(original);original=None
    for i,(_,text) in enumerate(layers):(output/f'original_layer_{i}.usda').write_text(text)
    (output/'original_layers.json').write_text(json.dumps([i for i,_ in layers],indent=2))
    timing=(timeline.get_start_time(),timeline.get_end_time(),timeline.is_looping())
    stage=build_course(config,fixture,fixture_config,path);stage.GetRootLayer().Export(str(output/'course.usda'));stage=None
    result={'execution':'STARTED','errors':[],'pid':os.getpid(),'scope':config['scope'],'trials':[],
            'source_sha256':{'runner':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),'fixture':fixture_sha,'navigation':nav_sha,'kinematics':kin_sha,'trajectory':trajectory_sha}}
    stream=(output/'samples.jsonl').open('x');contacts=(output/'contacts.jsonl').open('x')
    active_trial=-1;active_phase='initial';contact_errors=[];counts={};art=None;zero=None;wall_start=time.monotonic()
    def event(name):
        with (output/'events.jsonl').open('a') as f:f.write(json.dumps({'event':name,'wall_s':time.monotonic(),'trial':active_trial})+'\n')
    def contact_callback(headers,data):
        try:
            for header in headers:
                actors=[str(PhysicsSchemaTools.intToSdfPath(header.actor0)),str(PhysicsSchemaTools.intToSdfPath(header.actor1))]
                if not any(a.startswith('/Lab/') for a in actors) or not header.num_contact_data:continue
                counts.setdefault(active_trial,{'ground':0,'obstacle':0,'other':0})[contact_kind(actors)]+=1
                points=[]
                for index in range(header.contact_data_offset,header.contact_data_offset+header.num_contact_data):
                    d=data[index];points.append({'position':list(d.position),'normal':list(d.normal),'impulse':list(d.impulse),'separation':d.separation})
                contacts.write(json.dumps({'trial':active_trial,'phase':active_phase,'sim_s':float(SimulationManager.get_simulation_time()),'actors':actors,'points':points},allow_nan=False)+'\n')
        except Exception as exc:contact_errors.append(str(exc))
    subscription=get_physx_simulation_interface().subscribe_contact_report_events(contact_callback)
    geometry=fixture.fixture_geometry(fixture_config);kin=kin_module.SwerveKinematics(geometry)
    try:
        for trial in range(config['repetitions']):
            active_trial=trial;active_phase='initial';counts[trial]={'ground':0,'obstacle':0,'other':0}
            ok,message=await ctx.open_stage_async(str(output/'course.usda'))
            if not ok:raise RuntimeError(message)
            timeline.set_looping(False);timeline.set_end_time(config['max_sim_s']+30);timeline.play();event('timeline_play')
            for _ in range(12):await app.next_update_async()
            art=Articulation('/Lab/Chassis');names=list(art.dof_names);zero=np.zeros((1,len(names)),np.float32)
            si=[names.index('steer_'+w['side']) for w in geometry['wheels']];wi=[names.index('wheel_'+w['side']) for w in geometry['wheels']]
            odom=np.zeros(3);last_time=None;last_written=None;trial_record={'trial':trial,'phases':[],'dof_names':names,'actual_masses':art.get_link_masses().numpy().tolist()}
            def sample():
                nonlocal odom,last_time
                stamp=float(SimulationManager.get_simulation_time());q=art.get_dof_positions().numpy()[0].astype(float);dq=art.get_dof_velocities().numpy()[0].astype(float)
                measured=kin.forward(q[si],dq[wi])['twist'];dt=0. if last_time is None else stamp-last_time
                odom=advance_odometry(odom,measured,dt);last_time=stamp
                pos,quat=art.get_world_poses();pos=pos.numpy()[0].astype(float);quat=quat.numpy()[0].astype(float)
                lv,av=art.get_velocities();lv=lv.numpy()[0].astype(float);av=av.numpy()[0].astype(float)
                w,x,y,z=quat;yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));c,s=math.cos(yaw),math.sin(yaw)
                return {'sim_s':stamp,'wall_s':time.monotonic(),'trial':trial,'q':q.tolist(),'dq':dq.tolist(),'wheel_twist':measured.tolist(),'odometry':odom.tolist(),
                        'position':pos.tolist(),'quaternion_wxyz':quat.tolist(),'world_linear':lv.tolist(),'world_angular':av.tolist(),
                        'body_twist':[c*lv[0]+s*lv[1],-s*lv[0]+c*lv[1],av[2]],'tilt_rad':math.acos(float(np.clip(1-2*(x*x+y*y),-1,1)))}
            async def phase(name,seconds,emergency=False):
                nonlocal active_phase,last_written
                active_phase=name;start=float(SimulationManager.get_simulation_time());phase_wall=time.monotonic();sample_count=0
                while float(SimulationManager.get_simulation_time())-start<seconds:
                    if time.monotonic()-phase_wall>(30 if emergency else config['max_wall_s']):raise TimeoutError('Phase feedback timeout')
                    if not emergency and time.monotonic()-wall_start>config['max_wall_s']:raise TimeoutError('Experiment wall budget')
                    row=sample();elapsed=row['sim_s']-start
                    if not emergency and np.linalg.norm(row['position'][:2])>config['max_radius_m']:raise RuntimeError('Physical containment exceeded')
                    if not emergency and contact_errors:raise RuntimeError('Contact recorder failed: '+contact_errors[-1])
                    desired,feedforward=reference.at(elapsed) if name=='tracking' else (np.array(config['goal'] if 'stop' in name else config['start']),np.zeros(2))
                    command=feedback_command(odom,desired,feedforward,config) if name=='tracking' else np.zeros(3)
                    target=kin.inverse(command,np.array(row['q'])[si],alignment_gate=True,align_threshold=config['alignment_threshold_rad'])
                    qp=zero.copy();qv=zero.copy();qp[0,si]=target.steer_rad;qv[0,wi]=target.wheel_rad_s
                    art.set_dof_position_targets(qp);art.set_dof_velocity_targets(qv)
                    if last_written is None or row['sim_s']>last_written:
                        row.update(phase=name,phase_s=elapsed,reference_position=desired.tolist(),reference_velocity=feedforward.tolist(),command=command.tolist(),target_steer=target.steer_rad.tolist(),target_wheel_rate=target.wheel_rad_s.tolist())
                        stream.write(json.dumps(row,allow_nan=False)+'\n');stream.flush();sample_count+=1;last_written=row['sim_s']
                    await app.next_update_async()
                trial_record['phases'].append({'name':name,'start_sim_s':start,'end_sim_s':float(SimulationManager.get_simulation_time()),'samples':sample_count})
            async def picture(label):
                from isaacsim.core.utils.viewports import set_camera_view
                from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
                set_camera_view(eye=np.array([3.,-4.,4.]),target=np.array([1.,0.,0.]))
                capture=capture_viewport_to_file(get_active_viewport(),file_path=str(output/f'trial_{trial}_{label}.png'))
                await capture.wait_for_result()
            await phase('settle',config['settle_s']);await picture('start')
            await phase('tracking',duration)
            await phase('stop',config['stop_s']);await picture('stopped')
            trial_record['contacts']=dict(counts[trial]);result['trials'].append(trial_record)
            contacts.flush();event('trial_complete');timeline.stop()
            for _ in range(3):await app.next_update_async()
            art=None
        result['execution']='COMPLETED'
    except Exception:
        result['execution']='FAIL';result['errors'].append(traceback.format_exc())
    finally:
        if art is not None and zero is not None:
            try:
                art.set_dof_velocity_targets(zero)
                await phase('emergency_stop',config['stop_s'],emergency=True)
            except Exception:result['errors'].append('emergency stop: '+traceback.format_exc())
        art=None;subscription=None
        try:contacts.close()
        except Exception as exc:result['errors'].append('close contacts: '+str(exc))
        result['contact_errors']=contact_errors;result['contact_counts']=counts;result['elapsed_wall_s']=time.monotonic()-wall_start
        await fixture.restore_original(ctx,timeline,app,output,result,original_path,layers,timing,event,stream)
    print(json.dumps({k:v for k,v in result.items() if 'layer_sha256' not in k}))
    return result


def contact_kind(actors):
    if any(a.startswith('/Lab/Obstacles/') for a in actors):return 'obstacle'
    if '/Lab/GroundPlane' in actors:return 'ground'
    return 'other'


def phase_covered(rows, receipts, duration, gap):
    if not rows or len(receipts)!=1:return False
    receipt=receipts[0];times=np.array([r['sim_s'] for r in rows])
    return bool(receipt['samples']==len(rows)
                and receipt['end_sim_s']-receipt['start_sim_s']>=duration-1e-9
                and 0<=rows[0]['phase_s']<=gap
                and duration-gap<=rows[-1]['phase_s']<=duration+gap
                and times[-1]<=receipt['end_sim_s']
                and np.all(np.diff(times)>0)
                and np.allclose(times-receipt['start_sim_s'],[r['phase_s'] for r in rows],atol=1e-7,rtol=0))


def analyze(run_path):
    nav,_=source_module('unarmed_navigation_experiment.py');evidence,_=source_module('analyze_unarmed_swerve.py')
    config=json.loads((run_path/'PROTOCOL.json').read_text());execution=json.loads((run_path/'EXECUTION.json').read_text())
    rows=[json.loads(x) for x in (run_path/'samples.jsonl').read_text().splitlines()];criteria=config['criteria'];trials=[]
    contact_rows=[json.loads(x) for x in (run_path/'contacts.jsonl').read_text().splitlines()]
    expected_duration=json.loads((run_path/'PLAN.json').read_text())['reference_duration_s']+config['goal_hold_s']
    for trial in range(config['repetitions']):
        sample=[r for r in rows if r['trial']==trial];track=[r for r in sample if r['phase']=='tracking'];stop=[r for r in sample if r['phase']=='stop']
        if not track or not stop:
            trials.append({'trial':trial,'status':'NOT_TESTED','reason':'missing physical tracking or stop samples'});continue
        pos=np.array([r['position'][:2] for r in track]);ref=np.array([r['reference_position'] for r in track]);odom=np.array([r['odometry'][:2] for r in track]);t=np.array([r['sim_s'] for r in track])
        errors=np.linalg.norm(pos-ref,axis=1);stop_result=evidence.stop_evidence(stop,criteria,config['stop_s'])
        contact={kind:sum(r['trial']==trial and contact_kind(r['actors'])==kind for r in contact_rows) for kind in ('ground','obstacle','other')}
        all_pos=np.array([r['position'][:2] for r in sample]);all_times=np.array([r['sim_s'] for r in sample])
        collision_segments=sum(not nav.clear_segment(a,b,config) for a,b in zip(all_pos[:-1],all_pos[1:]))
        metrics={'trial':trial,'samples':len(sample),'tracking_samples':len(track),'tracking_rms_m':float(np.sqrt(np.mean(errors**2))),'tracking_max_m':float(errors.max()),
                 'tracking_terminal_error_m':float(np.linalg.norm(pos[-1]-config['goal'])),'terminal_error_m':float(np.linalg.norm(np.array(stop[-1]['position'][:2])-config['goal'])),'max_all_phase_gap_s':float(np.max(np.diff(all_times))),'odometry_position_rms_m':float(np.sqrt(np.mean(np.sum((odom-pos)**2,axis=1)))),
                 'actual_path_length_m':float(np.linalg.norm(np.diff(pos,axis=0),axis=1).sum()),'physical_peak_speed_m_s':float(max(np.linalg.norm(r['world_linear'][:2]) for r in track)),
                 'max_tilt_deg':float(np.degrees(max(r['tilt_rad'] for r in sample))),'max_tracking_gap_s':float(np.max(np.diff(t))),'contacts':contact,'conservative_collision_segments':int(collision_segments),'stop':stop_result}
        receipts=[x for x in execution.get('trials',[]) if x.get('trial')==trial]
        phase_receipts=[p for x in receipts for p in x.get('phases',[]) if p.get('name')=='tracking']
        coverage=phase_covered(track,phase_receipts,expected_duration,criteria['max_sample_gap_s'])
        stop_receipts=[p for x in receipts for p in x.get('phases',[]) if p.get('name')=='stop']
        stop_coverage=phase_covered(stop,stop_receipts,config['stop_s'],criteria['max_sample_gap_s'])
        checks={'coverage':coverage,'stop_coverage':stop_coverage,'tracking':metrics['tracking_rms_m']<=criteria['tracking_rms_m'],'goal':metrics['terminal_error_m']<=criteria['terminal_error_m'],
                'tilt':metrics['max_tilt_deg']<=criteria['max_tilt_deg'],'sampling':bool(np.all(np.diff(all_times)>0)) and metrics['max_all_phase_gap_s']<=criteria['max_sample_gap_s']+1e-9,
                'physics_contact_monitor_active':contact.get('ground',0)>0,'no_obstacle_contact':contact.get('obstacle',-1)==0,'geometry_clear':collision_segments==0,'stop':stop_result['status']=='PASS'}
        metrics.update(checks=checks,status='PASS' if all(checks.values()) else 'FAIL');trials.append(metrics)
    checks={'execution':execution.get('execution')=='COMPLETED' and not execution.get('errors'),'contact_recording':not execution.get('contact_errors'),
            'scene_restored':execution.get('original_all_layers_content_unchanged') is True,'timeline_stopped':execution.get('fixture_timeline_stopped') is True}
    result={'status':'PASS_WITH_LIMITS' if all(checks.values()) and len(trials)==config['repetitions'] and all(t['status']=='PASS' for t in trials) else 'FAIL',
            'scope':'Actual PhysX unarmed obstacle-course tracking with wheel odometry feedback; not CPU plant or sensor/hardware navigation acceptance',
            'checks':checks,'trials':trials,'protocol_sha256':hashlib.sha256((run_path/'PROTOCOL.json').read_bytes()).hexdigest()}
    out=run_path/'analysis';out.mkdir(exist_ok=False);
    import csv
    with (out/'trajectory.csv').open('w') as f:
        writer=csv.writer(f);writer.writerow(['trial','phase','sim_s','reference_x_m','reference_y_m','physx_x_m','physx_y_m','odom_x_m','odom_y_m','physical_vx_m_s','physical_vy_m_s','physical_yaw_rate_rad_s'])
        for row in rows:writer.writerow([row['trial'],row['phase'],row['sim_s'],*row['reference_position'],*row['position'][:2],*row['odometry'][:2],*row['body_twist']])
    (out/'RESULT.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,axes=plt.subplots(1,3,figsize=(15,4))
    path=np.loadtxt(run_path/'path.csv',delimiter=',',ndmin=2);axes[0].plot(path[:,0],path[:,1],'k--',label='planned path')
    for a,b,c,d in config['obstacles']:axes[0].add_patch(Rectangle((a,b),c-a,d-b,color='.5'))
    for trial in range(config['repetitions']):
        sample=[r for r in rows if r['trial']==trial and r['phase']=='tracking']
        if not sample:continue
        t=np.array([r['phase_s'] for r in sample]);p=np.array([r['position'][:2] for r in sample]);r=np.array([r['reference_position'] for r in sample]);o=np.array([r['odometry'][:2] for r in sample])
        axes[0].plot(p[:,0],p[:,1],label=f'PhysX trial {trial}');axes[1].plot(t,np.linalg.norm(p-r,axis=1),label=f'tracking {trial}');axes[1].plot(t,np.linalg.norm(p-o,axis=1),'--',label=f'odometry {trial}')
        axes[2].plot(t,[np.linalg.norm(x['world_linear'][:2]) for x in sample],label=f'PhysX {trial}')
    axes[0].set(aspect='equal',xlabel='x (m)',ylabel='y (m)');axes[1].set(xlabel='simulated route time (s)',ylabel='position error (m)');axes[2].set(xlabel='simulated route time (s)',ylabel='physical speed (m/s)')
    for ax in axes:ax.legend(fontsize=7);ax.grid(alpha=.2)
    fig.tight_layout();fig.savefig(out/'physical_tracking.png',dpi=160);fig.savefig(out/'physical_tracking.pdf');plt.close(fig)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--analyze',type=Path,required=True);args=parser.parse_args()
    result=analyze(args.analyze);print(json.dumps(result,indent=2));raise SystemExit(0 if result['status']=='PASS_WITH_LIMITS' else 1)
