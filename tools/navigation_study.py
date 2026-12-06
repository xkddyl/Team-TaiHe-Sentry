"""Paired CPU navigation study using the existing educational baseline.

This is not an upstream algorithm reproduction or a physical robot controller.
"""
import argparse
import copy
import csv
import hashlib
import json
import platform
import time
import tracemalloc
from pathlib import Path
import sys

import numpy as np
import scipy

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from tools.unarmed_navigation_experiment import astar, Reference, MPC, MPCSolveError, clearance, clear_segment


COLUMNS = ['t', 'truth_x', 'truth_y', 'observed_x', 'observed_y', 'reference_x', 'reference_y',
           'plant_vx', 'plant_vy', 'command_x', 'command_y', 'disturbance_vx', 'disturbance_vy',
           'tracking_error', 'clearance', 'solve_wall_s', 'solver_iterations', 'command_applied']


def rollout(config, model, controller, seed, reference, output):
    dt=config['dt_s']; steps=int((reference.knots[-1]+4)/dt)+1
    tape=np.random.default_rng(seed).normal(0,config['velocity_disturbance_std_m_s'],(steps,2))
    delay=int(round(model['observation_delay_s']/dt))
    position=np.array(config['start'],float);velocity=np.zeros(2);previous=np.zeros(2)
    states=[position.copy()];mpc=MPC(config);rows=[];failure=None;diagnostics=[]
    wall=time.perf_counter();cpu=time.process_time()
    for k in range(steps+1):
        t=k*dt;desired,feedforward=reference.at(t);observed=states[max(0,k-delay)]
        terminal=k==steps;command=previous.copy();solve=0.;iterations=0
        if not terminal:
            begin=time.perf_counter()
            try:
                if controller=='mpc':
                    command,iterations=mpc.command(observed,previous,reference,t)
                    diagnostics.append(dict(step=k,**mpc.last_diagnostics))
                else:command=feedforward+1.5*(desired-observed)
            except MPCSolveError as exc:
                failure=dict(step=k,time_s=t,**exc.diagnostics);terminal=True
            solve=time.perf_counter()-begin
            if not terminal:
                bound=config['control_component_bound_m_s'];rate=config['control_acceleration_bound_m_s2']*dt
                command=np.clip(np.clip(command,-bound,bound),previous-rate,previous+rate)
            solve=time.perf_counter()-begin
        disturbance=np.zeros(2) if terminal else tape[k]+np.array(model['velocity_bias'])
        rows.append([t,*position,*observed,*desired,*velocity,*command,*disturbance,
                     np.linalg.norm(position-desired),clearance(position,config),solve,iterations,int(not terminal)])
        if terminal:break
        velocity+=(command-velocity)*(1-np.exp(-dt/model['tau_s']))
        position=position+(velocity+disturbance)*dt;previous=command;states.append(position.copy())
    data=np.asarray(rows)
    np.savetxt(output.with_suffix('.csv'),data,delimiter=',',header=','.join(COLUMNS))
    output.with_suffix('.solver.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in diagnostics))
    metrics=evaluate_trace(data,config)
    metrics.update(controller=controller,seed=seed,model=model['name'],failure=failure,
                   trace=output.with_suffix('.csv').name,disturbance_tape_sha256=hashlib.sha256(tape.tobytes()).hexdigest(),
                   wall_s=time.perf_counter()-wall,process_cpu_s=time.process_time()-cpu,
                   status='COMPLETED' if failure is None else 'SOLVER_FAILURE')
    return metrics


def evaluate_trace(data,config):
    """Evaluate truth, never the controller's delayed observation or reference."""
    if data.ndim!=2 or data.shape[1]!=len(COLUMNS) or not len(data) or not np.isfinite(data).all():
        raise ValueError('Trace must contain finite complete rows')
    if data[-1,17]!=0 or np.any(data[:-1,17]!=1) or np.any(np.diff(data[:,0])<=0):
        raise ValueError('Trace requires ordered times and a terminal observation')
    truth=data[:,1:3];reference=data[:,5:7];errors=np.linalg.norm(truth-reference,axis=1)
    collisions=sum(not clear_segment(a,b,config) for a,b in zip(truth[:-1],truth[1:]))
    applied=data[data[:,17]==1];commands=applied[:,9:11]
    rate=config['control_acceleration_bound_m_s2']*config['dt_s']
    residual=max(0.,float(np.max(np.abs(commands)))-config['control_component_bound_m_s'],
                 float(np.max(np.abs(np.diff(np.vstack([np.zeros(2),commands]),axis=0))))-rate) if len(commands) else 0.
    return {'tracking_rms_m':float(np.sqrt(np.mean(errors**2))),'tracking_max_m':float(errors.max()),
            'terminal_error_m':float(np.linalg.norm(truth[-1]-config['goal'])),
            'collision_samples':int(sum(clearance(p,config)<0 for p in truth)),
            'collision_segments':int(collisions),'minimum_sample_clearance_m':float(min(clearance(p,config) for p in truth)),
            'actual_path_length_m':float(np.linalg.norm(np.diff(truth,axis=0),axis=1).sum()),
            'command_residual':residual,'controller_p95_wall_s':float(np.quantile(applied[:,15],.95)) if len(applied) else None,
            'deadline_misses':int(sum(applied[:,15]>config['dt_s'])),'samples':len(data),'final_time_s':float(data[-1,0])}


def classify_trial(metrics, criteria):
    checks={'execution':metrics['status']=='COMPLETED',
            'tracking':metrics['tracking_rms_m']<=criteria['tracking_rms_m'],
            'terminal':metrics['terminal_error_m']<=criteria['terminal_error_m'],
            'collision':metrics['collision_segments']==0 and metrics['collision_samples']==0,
            'commands':metrics['command_residual']<=criteria['command_residual_tolerance'],
            'deadline':metrics['deadline_misses']==0}
    return {'acceptance':'PASS' if all(checks.values()) else 'FAIL','checks':checks}


def verify_trial(data, config, model, metrics):
    """Recompute from stored truth and validate transitions against logged inputs."""
    errors=data[:,1:3]-data[:,5:7]
    rms=float(np.linalg.norm(errors)/np.sqrt(len(data)))
    terminal=float(np.linalg.norm(data[-1,1:3]-config['goal']))
    dt=config['dt_s'];v=data[:-1,7:9];u=data[:-1,9:11]
    next_v=v+(u-v)*(1-np.exp(-dt/model['tau_s']))
    next_x=data[:-1,1:3]+dt*(next_v+data[:-1,11:13])
    residual=float(max(np.max(np.abs(next_v-data[1:,7:9])),np.max(np.abs(next_x-data[1:,1:3])))) if len(data)>1 else 0.
    delay=int(round(model['observation_delay_s']/dt));observed=data[np.maximum(0,np.arange(len(data))-delay),1:3]
    checks={'rms':bool(np.isclose(rms,metrics['tracking_rms_m'],rtol=0,atol=1e-12)),
            'terminal':bool(np.isclose(terminal,metrics['terminal_error_m'],rtol=0,atol=1e-12)),
            'transitions':residual<1e-12,'observation_delay':bool(np.allclose(data[:,3:5],observed,rtol=0,atol=1e-12)),
            'terminal_retained':bool(data[-1,17]==0),'finite':bool(np.isfinite(data).all())}
    return {'pass':all(checks.values()),'checks':checks,'max_transition_residual':residual}


def verify_traces(run):
    result=json.loads((run/'RESULT.json').read_text());protocol=json.loads((run/'PROTOCOL.json').read_text())
    models={m['name']:m for m in protocol['models']};receipts=[]
    for trial in result['trials']:
        config=json.loads((run/trial['map']/'CONFIG.json').read_text())
        data=np.loadtxt(run/trial['map']/trial['trace'],delimiter=',',ndmin=2)
        receipts.append(dict(map=trial['map'],model=trial['model'],controller=trial['controller'],seed=trial['seed'],
                             **verify_trial(data,config,models[trial['model']],trial)))
    return {'status':'PASS' if receipts and all(x['pass'] for x in receipts) else 'FAIL','trials':receipts,
            'scope':'CSV recomputation and independent state-transition/observation checks; not real-world validation'}


def polynomial_study(protocol,output):
    """Analytic one-segment variational minimizers, not MINCO optimization."""
    cfg=protocol['reference_study'];T=cfg['duration_s'];distance=cfg['distance_m'];t=np.linspace(0,T,1001)
    result=[];curves=[]
    for order,coeff in [(3,[0,0,0,10,-15,6]),(4,[0,0,0,0,35,-84,70,-20])]:
        poly=np.polynomial.Polynomial(coeff);derivatives=[distance*poly.deriv(k)(t/T)/T**k for k in range(5)]
        costs={}
        for k in [3,4]:
            q=poly.deriv(k);integral=(q*q).integ()
            costs[str(k)]=float(distance**2/T**(2*k-1)*(integral(1)-integral(0)))
        rows=np.column_stack([t,*derivatives]);np.savetxt(output/f'order_{order}.csv',rows,delimiter=',',header='t,p,v,a,jerk,snap')
        curves.append((order,rows));result.append({'derivative_order_minimized':order,'degree':2*order-1,'duration_s':T,
            'distance_m':distance,'squared_derivative_integrals':costs,'sampled_peak_abs_derivatives':{str(k):float(np.max(np.abs(derivatives[k]))) for k in range(1,5)},
            'zero_endpoint_derivatives':list(range(1,order)),
            'scope':'single segment, endpoints and derivatives fixed; not global multi-waypoint optimization'})
    return result,curves


def solver_probes(base):
    reference=Reference(np.array([[0.,0.],[1.,1.]]),.25);out=[]
    for name,config,position,previous,t in [
        ('infeasible_first_step',base,np.zeros(2),np.array([2.,0.]),0.),
        ('iteration_budget',dict(base,mpc_max_iterations=1),np.zeros(2),np.zeros(2),1.),
        ('nonfinite_input',base,np.array([np.nan,0.]),np.zeros(2),0.)]:
        try:
            MPC(config).command(position,previous,reference,t);out.append({'name':name,'unexpected_success':True})
        except MPCSolveError as exc:out.append({'name':name,**exc.diagnostics})
    expected={'infeasible_first_step':'INFEASIBLE_FIRST_STEP','iteration_budget':'ITERATION_LIMIT','nonfinite_input':'INVALID_INPUT'}
    for item in out:
        item['expected_reason']=expected[item['name']]
        item['pass']=item.get('reason')==item['expected_reason']
    return out


def study(protocol,output):
    output.mkdir(parents=True,exist_ok=False)
    base=json.loads((ROOT/protocol['base_config']).read_text())
    (output/'PROTOCOL.json').write_text(json.dumps(protocol,indent=2)+'\n')
    (output/'BASE_CONFIG.json').write_text(json.dumps(base,indent=2)+'\n')
    environment={'python':platform.python_version(),'numpy':np.__version__,'scipy':scipy.__version__,'platform':platform.platform(),
        'source_sha256':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path(__file__),ROOT/'tools/unarmed_navigation_experiment.py']}}
    (output/'ENVIRONMENT.json').write_text(json.dumps(environment,indent=2)+'\n')
    result={'scope':protocol['scope'],'plans':[],'trials':[],'paired_differences':[],'solver_probes':solver_probes(base)}
    result['polynomials'],polynomials=polynomial_study(protocol,output)
    for scenario in protocol['maps']:
        config=copy.deepcopy(base);config.update({k:scenario[k] for k in ['bounds','obstacles','start','goal']})
        folder=output/scenario['name'];folder.mkdir();(folder/'CONFIG.json').write_text(json.dumps(config,indent=2)+'\n')
        path=None
        for repeat in range(protocol['planning_repeats']):
            tracemalloc.start();start=time.perf_counter();cpu=time.process_time()
            try:
                path,expanded,discovered=astar(config);plan={'status':'FOUND','expanded':expanded,'discovered':discovered,
                    'path_length_m':float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum())}
            except RuntimeError as exc:
                plan={'status':'NO_PATH','message':str(exc)}
            plan.update(map=scenario['name'],repeat=repeat,wall_s=time.perf_counter()-start,process_cpu_s=time.process_time()-cpu,
                        python_peak_bytes=tracemalloc.get_traced_memory()[1],expected=scenario['expected_plan'])
            plan['acceptance']='PASS' if plan['status']==plan['expected'] and plan['wall_s']<=protocol['criteria']['planning_wall_s'] else 'FAIL'
            tracemalloc.stop();result['plans'].append(plan)
        (folder/'PLANNING.json').write_text(json.dumps(result['plans'][-protocol['planning_repeats']:],indent=2)+'\n')
        if path is None:continue
        np.savetxt(folder/'path.csv',path,delimiter=',',header='x,y');reference=Reference(path,config['reference_peak_speed_m_s'])
        for model in protocol['models']:
            for seed in protocol['seeds']:
                for controller in protocol['controllers']:
                    metrics=rollout(config,model,controller,seed,reference,folder/f"{model['name']}_{controller}_{seed}")
                    metrics['map']=scenario['name'];c=protocol['criteria']
                    metrics.update(classify_trial(metrics,c))
                    result['trials'].append(metrics)
                    with (output/'trials.jsonl').open('a') as f:f.write(json.dumps(metrics,allow_nan=False)+'\n')
        print('completed map',scenario['name'],flush=True)
    for scenario in protocol['maps']:
        if scenario['expected_plan']!='FOUND':continue
        for model in protocol['models']:
            paired=[];excluded=[]
            for seed in protocol['seeds']:
                selected={r['controller']:r for r in result['trials'] if r['map']==scenario['name'] and r['model']==model['name'] and r['seed']==seed}
                if len(selected)!=2:
                    excluded.append({'seed':seed,'reason':'missing trial'});continue
                a,b=selected['feedforward_p'],selected['mpc'];assert a['disturbance_tape_sha256']==b['disturbance_tape_sha256']
                if a['status']=='COMPLETED' and b['status']=='COMPLETED':paired.append({'seed':seed,'mpc_minus_p_rms_m':b['tracking_rms_m']-a['tracking_rms_m']})
                else:excluded.append({'seed':seed,'p_status':a['status'],'mpc_status':b['status']})
            result['paired_differences'].append({'map':scenario['name'],'model':model['name'],'pairs':paired,'excluded':excluded,
                'mean_m':float(np.mean([p['mpc_minus_p_rms_m'] for p in paired])) if paired else None,'range_m':[min(p['mpc_minus_p_rms_m'] for p in paired),max(p['mpc_minus_p_rms_m'] for p in paired)] if paired else None})
    expected_trials=sum(x['expected_plan']=='FOUND' for x in protocol['maps'])*len(protocol['models'])*len(protocol['controllers'])*len(protocol['seeds'])
    result['execution']='COMPLETED' if len(result['trials'])==expected_trials else 'INCOMPLETE'
    result['probe_checks_passed']=all(p['pass'] for p in result['solver_probes'])
    result['acceptance_counts']={s:sum(r['acceptance']==s for r in result['trials']) for s in ['PASS','FAIL']}
    result['limitations']=['Three synthetic feasible maps; five paired seeds are not population inference.',
        'No upstream implementation reproduced; no real perception or PhysX navigation.',
        'Swept collision is exact for the declared piecewise-linear discrete plant, not continuous vehicle dynamics.',
        'Controller observation is delayed model truth, explicitly ideal otherwise; no estimator validation.',
        'No collision constraints in MPC; successful optimization is not navigation safety.',
        'Solver probes are separate from paired tracking trials. Timing includes interpreter and OS variability.']
    (output/'RESULT.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    plot_results(result,polynomials,output)
    return result


def plot_results(result,polynomials,output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    names=sorted({r['map'] for r in result['trials']});fig,axes=plt.subplots(1,len(names),figsize=(13,4))
    for name,ax in zip(names,np.atleast_1d(axes)):
        config=json.loads((output/name/'CONFIG.json').read_text());path=np.loadtxt(output/name/'path.csv',delimiter=',',ndmin=2)
        for a,b,c,d in config['obstacles']:ax.add_patch(Rectangle((a,b),c-a,d-b,color='.5'))
        ax.plot(path[:,0],path[:,1],'k--',label='planned geometry')
        model=[r['model'] for r in result['trials'] if r['map']==name][-1]
        for controller in ['feedforward_p','mpc']:
            data=np.loadtxt(output/name/f'{model}_{controller}_0.csv',delimiter=',',ndmin=2)
            ax.plot(data[:,1],data[:,2],label=controller)
        ax.set(title=name+' / '+model+' seed 0',aspect='equal',xlim=(0,6),ylim=(0,4));ax.legend(fontsize=7)
    fig.tight_layout();fig.savefig(output/'paths.png',dpi=160);plt.close(fig)
    fig,ax=plt.subplots(figsize=(12,5));pairs=result['paired_differences']
    for i,r in enumerate(pairs):
        ax.scatter([i]*len(r['pairs']),[p['mpc_minus_p_rms_m'] for p in r['pairs']],s=16)
    ax.axhline(0,color='black',lw=.7);ax.set_xticks(range(len(pairs)),[r['map']+'/'+r['model'] for r in pairs],rotation=30,ha='right');ax.set_ylabel('MPC minus feedforward P tracking RMS (m)');ax.set_title('All complete pairs shown; solver failures listed separately; negative favors MPC')
    fig.tight_layout();fig.savefig(output/'paired_errors.png',dpi=160);fig.savefig(output/'paired_errors.pdf');plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(9,6))
    for order,data in polynomials:
        for k,ax in enumerate(axes.flat):ax.plot(data[:,0],data[:,k+2],label='min derivative '+str(order));ax.set_ylabel(['velocity','acceleration','jerk','snap'][k]);ax.set_xlabel('time (s)');ax.legend()
    fig.tight_layout();fig.savefig(output/'polynomial_derivatives.png',dpi=160);plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol',type=Path,default=ROOT/'config/navigation_study.json')
    group=parser.add_mutually_exclusive_group(required=True);group.add_argument('--output',type=Path);group.add_argument('--verify-traces',type=Path)
    args=parser.parse_args()
    if args.verify_traces:
        r=verify_traces(args.verify_traces);print(json.dumps(r,indent=2));raise SystemExit(0 if r['status']=='PASS' else 1)
    r=study(json.loads(args.protocol.read_text()),args.output)
    print(json.dumps({'execution':r['execution'],'acceptance_counts':r['acceptance_counts']}))
    raise SystemExit(0 if r['execution']=='COMPLETED' and r['probe_checks_passed'] else 1)
