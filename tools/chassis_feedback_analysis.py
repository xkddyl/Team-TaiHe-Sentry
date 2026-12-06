"""Post-process measured Chassis Physics Experiment feedback; never commands Isaac."""
import argparse,csv,json
from pathlib import Path
import numpy as np
from tools.physx_path_experiment import advance_odometry


def integrate_body(times,velocities,method):
    pose=np.zeros(3);result=[pose.copy()]
    for i,dt in enumerate(np.diff(times),1):
        velocity=velocities[i] if method=='right' else velocities[i-1] if method=='left' else (velocities[i]+velocities[i-1])/2
        pose=advance_odometry(pose,velocity,dt);result.append(pose.copy())
    return np.array(result)


def analyze(inputs,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False);results=[];curves=[]
    for label,folder in inputs:
        rows=[json.loads(x) for x in (folder/'samples.jsonl').read_text().splitlines()]
        for trial in sorted(set(r['trial'] for r in rows)):
            sample=[r for r in rows if r['trial']==trial];t=np.array([r['sim_s'] for r in sample]);p=np.array([r['position'][:2] for r in sample]);o=np.array([r['odometry'][:2] for r in sample]);wheel=np.array([r['wheel_twist'] for r in sample]);body=np.array([r['body_twist'] for r in sample]);world=np.array([r['world_linear'][:2] for r in sample]);ref=np.array([r['reference_position'] for r in sample]);goal=np.array(json.loads((folder/'PROTOCOL.json').read_text())['goal'])
            if not np.isfinite(np.concatenate([t,p.ravel(),o.ravel(),wheel.ravel(),body.ravel()])).all() or np.any(np.diff(t)<=0):raise ValueError('Invalid measured record')
            integrations={m:integrate_body(t,wheel,m)[:,:2] for m in ('right','left','trapezoid')}
            truth_int=np.vstack([np.zeros(2),np.cumsum((world[1:]+world[:-1])/2*np.diff(t)[:,None],axis=0)])
            mismatch=wheel-body
            q=np.array([r['quaternion_wxyz'] for r in sample]);yaw=np.arctan2(2*(q[:,0]*q[:,3]+q[:,1]*q[:,2]),1-2*(q[:,2]**2+q[:,3]**2))
            rotated=np.c_[np.cos(yaw)*mismatch[:,0]-np.sin(yaw)*mismatch[:,1],np.sin(yaw)*mismatch[:,0]+np.cos(yaw)*mismatch[:,1]]
            mismatch_integral=np.sum((rotated[1:]+rotated[:-1])/2*np.diff(t)[:,None],axis=0)
            record={'label':label,'trial':trial,'samples':len(sample),'max_gap_s':float(np.max(np.diff(t))),
                    'odom_goal_error_m':float(np.linalg.norm(o[-1]-goal)),'physical_goal_error_m':float(np.linalg.norm(p[-1]-goal)),
                    'terminal_odom_minus_physx_xy_m':(o[-1]-p[-1]).tolist(),
                    'recorded_odometry_replay_max_m':float(np.max(np.linalg.norm(integrations['right']-o,axis=1))),
                    'integration_terminal_xy_m':{k:v[-1].tolist() for k,v in integrations.items()},
                    'trapezoid_vs_right_terminal_m':float(np.linalg.norm(integrations['trapezoid'][-1]-integrations['right'][-1])),
                    'physical_velocity_integral_vs_displacement_m':float(np.linalg.norm(truth_int[-1]-(p[-1]-p[0]))),
                    'wheel_fk_minus_body_translation_rms_m_s':float(np.sqrt(np.mean(np.sum(mismatch[:,:2]**2,axis=1)))),
                    'wheel_fk_minus_body_yaw_rms_rad_s':float(np.sqrt(np.mean(mismatch[:,2]**2))),
                    'body_residual_rotated_with_truth_yaw_integral_m':mismatch_integral.tolist(),
                    'interpretation':'Actual joint-FK/body-velocity disagreement is observed; integral method sensitivity is measured, not proof of friction or radius root cause. Truth yaw used offline only.'}
            results.append(record);curves.append((label,trial,t,p,o,ref,world,mismatch))
            with (output/f'{label}_{trial}_feedback.csv').open('w') as f:
                writer=csv.writer(f);writer.writerow(['sim_s','wheel_vx','wheel_vy','wheel_wz','physx_body_vx','physx_body_vy','physx_body_wz','odom_error_x_m','odom_error_y_m'])
                writer.writerows([stamp,*w,*b,*(od-po)] for stamp,w,b,od,po in zip(t,wheel,body,o,p))
    (output/'ODOMETRY.json').write_text(json.dumps(results,indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg');import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(12,8))
    for label,trial,t,p,o,ref,world,mismatch in curves:
        if trial:continue
        elapsed=t-t[0];axes[0,0].plot(p[:,0],p[:,1],label=label+' PhysX');axes[0,0].plot(ref[:,0],ref[:,1],'--',label=label+' reference')
        axes[0,1].plot(elapsed,np.linalg.norm(world,axis=1),label=label)
        axes[1,0].plot(elapsed,np.linalg.norm(o-p,axis=1),label=label)
        axes[1,1].plot(elapsed,np.linalg.norm(mismatch[:,:2],axis=1),label=label)
    axes[0,0].set(xlabel='x (m)',ylabel='y (m)',aspect='equal');axes[0,1].set(xlabel='simulation time since first sample (s)',ylabel='actual speed (m/s)');axes[1,0].set(xlabel='simulation time since first sample (s)',ylabel='odometry vs PhysX position (m)');axes[1,1].set(xlabel='simulation time since first sample (s)',ylabel='joint FK vs body velocity residual (m/s)')
    for ax in axes.flat:ax.legend(fontsize=8);ax.grid(alpha=.3)
    fig.tight_layout();fig.savefig(output/'feedback_comparison.png',dpi=160);fig.savefig(output/'feedback_comparison.pdf');plt.close(fig)
    return results

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--baseline',type=Path,required=True);parser.add_argument('--continuous',type=Path);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    inputs=[('independent',args.baseline)]
    if args.continuous:inputs.append(('continuous',args.continuous))
    print(json.dumps(analyze(inputs,args.output),indent=2))
