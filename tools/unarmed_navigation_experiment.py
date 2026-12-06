"""CPU-only generic planar navigation laboratory; no ROS or robot actuator output."""
import argparse
import csv
import hashlib
import heapq
import json
import math
from pathlib import Path
import time
import tracemalloc
import numpy as np
from scipy.optimize import minimize, Bounds, LinearConstraint

ROOT=Path(__file__).resolve().parents[1]


def clearance(point,config):
    x,y=point;a,b,c,d=config['bounds']
    distances=[x-a,y-b,c-x,d-y]
    for a,b,c,d in config['obstacles']:
        dx=max(a-x,0,x-c);dy=max(b-y,0,y-d)
        distances.append(math.hypot(dx,dy) if dx or dy else -min(x-a,c-x,y-b,d-y))
    return min(distances)-config['robot_radius_m']


def _segment_rectangle_distance_squared(ax, ay, bx, by, rectangle):
    """Exact Euclidean segment/AABB distance, including rounded-corner clearance."""
    left, bottom, right, top = rectangle
    dx, dy = bx-ax, by-ay
    enter, leave = 0., 1.
    intersects = True
    for origin, delta, low, high in ((ax, dx, left, right), (ay, dy, bottom, top)):
        if delta == 0.:
            if origin < low or origin > high:
                intersects = False
                break
        else:
            first, last = (low-origin)/delta, (high-origin)/delta
            if first > last:
                first, last = last, first
            enter, leave = max(enter, first), min(leave, last)
            if enter > leave:
                intersects = False
                break
    if intersects:
        return 0.
    distance = float('inf')
    for x, y in ((ax, ay), (bx, by)):
        ex, ey = max(left-x, 0., x-right), max(bottom-y, 0., y-top)
        distance = min(distance, ex*ex + ey*ey)
    length_squared = dx*dx + dy*dy
    if length_squared:
        for x, y in ((left, bottom), (left, top), (right, bottom), (right, top)):
            t = min(1., max(0., ((x-ax)*dx + (y-ay)*dy)/length_squared))
            ex, ey = x-ax-t*dx, y-ay-t*dy
            distance = min(distance, ex*ex + ey*ey)
    return distance


def clear_segment(a,b,config,margin=0):
    # The circular footprint sweeps a capsule. Test its distance to the exact
    # rectangle, not a sampled centerline or a square-expanded obstacle.
    ax, ay = map(float, a); bx, by = map(float, b)
    required = config['robot_radius_m'] + margin
    if required < 0. or not all(math.isfinite(v) for v in (ax, ay, bx, by, required)):
        return False
    left, bottom, right, top = config['bounds']
    if min(ax,bx) < left+required or max(ax,bx) > right-required or min(ay,by) < bottom+required or max(ay,by) > top-required:
        return False
    for rectangle in config['obstacles']:
        left, bottom, right, top = rectangle
        if max(ax,bx) < left-required or min(ax,bx) > right+required or max(ay,by) < bottom-required or min(ay,by) > top+required:
            continue
        distance_squared = _segment_rectangle_distance_squared(ax,ay,bx,by,rectangle)
        if distance_squared < required*required:
            return False
        if required == 0. and distance_squared == 0.:
            # Zero-radius inputs must still reject passage through the interior.
            # The open rectangle can be crossed only if an endpoint is inside or
            # the segment intersects its interior after clipping both axes.
            lo, hi = 0., 1.
            for origin, delta, low, high in ((ax,bx-ax,left,right),(ay,by-ay,bottom,top)):
                if delta == 0.:
                    if not low < origin < high:
                        hi = -1.
                        break
                else:
                    first,last=sorted(((low-origin)/delta,(high-origin)/delta))
                    lo,hi=max(lo,first),min(hi,last)
            if lo < hi or (ax==bx and ay==by and left<ax<right and bottom<ay<top):
                return False
    return True


def astar(config):
    resolution=config['grid_m'];start=tuple(np.rint(np.array(config['start'])/resolution).astype(int));goal=tuple(np.rint(np.array(config['goal'])/resolution).astype(int))
    point = lambda p: (p[0]*resolution, p[1]*resolution)
    margin = config['planning_margin_m']
    if not clear_segment(point(start),point(start),config,margin) or not clear_segment(point(goal),point(goal),config,margin):
        raise RuntimeError('Start or goal is not collision-free')
    queue=[(math.dist(start,goal),0.,start)];cost={start:0.};parent={};expanded=0
    edge_clear = {}
    while queue:
        _,g,p=heapq.heappop(queue)
        if g!=cost[p]:continue
        expanded+=1
        if p==goal:break
        for dx,dy in [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]:
            q=(p[0]+dx,p[1]+dy)
            ng=g+math.hypot(dx,dy)
            if ng >= cost.get(q,float('inf')):
                continue
            key = (p,q) if p < q else (q,p)
            if key not in edge_clear:
                edge_clear[key] = clear_segment(point(p),point(q),config,margin)
            if not edge_clear[key]:
                continue
            cost[q]=ng;parent[q]=p;heapq.heappush(queue,(ng+math.dist(q,goal),ng,q))
    else:raise RuntimeError('No collision-free grid path')
    route=[goal]
    while route[-1]!=start:route.append(parent[route[-1]])
    path=np.array(route[::-1],float)*resolution
    # Visibility pruning preserves checked static-map clearance; not polynomial optimization.
    compact=[path[0]];i=0
    while i<len(path)-1:
        j=len(path)-1
        while not clear_segment(path[i],path[j],config,config['planning_margin_m']):j-=1
        compact.append(path[j]);i=j
    return np.array(compact),expanded,len(cost)


class Reference:
    def __init__(self,path,peak_speed):
        self.path=path;self.durations=1.875*np.linalg.norm(np.diff(path,axis=0),axis=1)/peak_speed
        self.knots=np.r_[0,np.cumsum(self.durations)]
    def at(self,t):
        if t>=self.knots[-1]:return self.path[-1].copy(),np.zeros(2)
        k=max(0,np.searchsorted(self.knots,t,side='right')-1);T=self.durations[k];s=(t-self.knots[k])/T
        h=10*s**3-15*s**4+6*s**5;dh=(30*s**2-60*s**3+30*s**4)/T
        delta=self.path[k+1]-self.path[k]
        return self.path[k]+h*delta,dh*delta


class MPCSolveError(RuntimeError):
    """A solver outcome, not a claim that every numerical failure is infeasible."""
    def __init__(self, diagnostics):
        self.diagnostics = diagnostics
        super().__init__('MPC: '+diagnostics['reason']+': '+diagnostics.get('message',''))


class MPC:
    def __init__(self,config):
        self.c=config;n=config['mpc_horizon'];dt=config['dt_s']
        self.B=np.kron(np.tril(np.ones((n,n)))*dt,np.eye(2))
        self.D=np.eye(2*n)-np.eye(2*n,k=-2)
        self.warm=np.zeros(2*n)
        self.last_diagnostics=None
    def command(self,position,previous,reference,t):
        c=self.c;n=c['mpc_horizon'];dt=c['dt_s']
        def reject(reason, **details):
            self.last_diagnostics=dict(reason=reason, **details)
            raise MPCSolveError(self.last_diagnostics)
        position=np.asarray(position,float);previous=np.asarray(previous,float)
        if position.shape!=(2,) or previous.shape!=(2,) or not np.isfinite(np.r_[position,previous,t]).all() or t<0:
            reject('INVALID_INPUT',message='finite 2D position/previous and nonnegative time required')
        bound=c['control_component_bound_m_s'];rate=c['control_acceleration_bound_m_s2']*dt
        if np.any(np.maximum(-bound,previous-rate)>np.minimum(bound,previous+rate)):
            reject('INFEASIBLE_FIRST_STEP',message='velocity bounds and first acceleration interval do not intersect')
        target=np.concatenate([reference.at(t+(k+1)*dt)[0] for k in range(n)])
        if target.shape!=(2*n,) or not np.isfinite(target).all():
            reject('INVALID_REFERENCE',message='finite horizon reference required')
        base=np.tile(position,n)-target;offset=np.r_[previous,np.zeros(2*n-2)];rate=c['control_acceleration_bound_m_s2']*dt
        B=self.B;D=self.D
        def objective(u):
            e=base+B@u;du=D@u-offset
            return 40*np.dot(e,e)+.02*np.dot(u,u)+.1*np.dot(du,du)
        def jac(u):return 80*B.T@(base+B@u)+.04*u+.2*D.T@(D@u-offset)
        result=minimize(objective,self.warm,jac=jac,method='SLSQP',bounds=Bounds(-c['control_component_bound_m_s'],c['control_component_bound_m_s']),constraints=LinearConstraint(D,offset-rate,offset+rate),options={'ftol':1e-7,'maxiter':c.get('mpc_max_iterations',40)})
        details={'solver_status':int(result.status),'iterations':int(result.nit),'message':str(result.message)}
        if not result.success:
            reject('ITERATION_LIMIT' if result.status==9 else 'SOLVER_FAILURE',**details)
        if np.shape(result.x)!=(2*n,) or not np.isfinite(result.x).all():
            reject('INVALID_SOLUTION',**details)
        violation=float(max(0.,np.max(np.abs(result.x))-bound,np.max(np.abs(D@result.x-offset))-rate))
        if violation>1e-6:
            reject('CONSTRAINT_VIOLATION',max_constraint_violation=violation,**details)
        self.last_diagnostics=dict(reason='SOLVED',max_constraint_violation=violation,**details)
        self.warm=np.r_[result.x[2:],result.x[-2:]]
        return result.x[:2],int(result.nit)


def experiment(config,output):
    output.mkdir(parents=True,exist_ok=False);(output/'PROTOCOL.json').write_text(json.dumps(config,indent=2)+'\n')
    tracemalloc.start();plan_start=time.perf_counter();cpu_start=time.process_time();path,expanded,visited=astar(config);planning=time.perf_counter()-plan_start;peak=tracemalloc.get_traced_memory()[1];tracemalloc.stop()
    reference=Reference(path,config['reference_peak_speed_m_s']);np.savetxt(output/'path.csv',path,delimiter=',',header='x_m,y_m')
    result={'scope':config['input_source'],'planning':{'wall_s':planning,'process_cpu_s':time.process_time()-cpu_start,'python_peak_bytes':peak,'expanded':expanded,'discovered':visited,'path_length_m':float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum()),'reference_duration_s':float(reference.knots[-1])},'runs':[],'limits':['Plant is an independent planar first-order velocity model, not PhysX or sensor-derived state.','MPC prediction uses an integrator; actuator lag and seeded velocity noise are in the plant only.','Trajectory is fixed-waypoint minimum-jerk interpolation, not MINCO or a collision-constrained polynomial optimizer.','No upstream implementation copied; no ROS, real hardware or Sentry actuator connection.']}
    integration_steps=int((reference.knots[-1]+4)/config['dt_s'])+1
    final_sim_s=integration_steps*config['dt_s']
    if final_sim_s>config['criteria']['max_sim_s']:raise RuntimeError('Frozen experiment duration insufficient')
    result['trace_contract']={'integration_steps':integration_steps,'final_sim_s':final_sim_s,'state':'State at sample time; each applied command drives the following interval.','terminal':'Last row is observation only (command_applied=0); command columns retain the previous command, and solve time/iterations are zero.'}
    traces={}
    for controller in ['feedforward_p','mpc']:
        for seed in config['seeds']:
            rng=np.random.default_rng(seed);position=np.array(config['start'],float);velocity=np.zeros(2);previous=np.zeros(2);mpc=MPC(config);rows=[];wall=time.perf_counter();cpu=time.process_time()
            for k in range(integration_steps):
                t=k*config['dt_s'];desired,feedforward=reference.at(t);begin=time.perf_counter()
                if controller=='mpc':command,iterations=mpc.command(position,previous,reference,t)
                else:command=feedforward+1.5*(desired-position);iterations=0
                bound=config['control_component_bound_m_s'];rate=config['control_acceleration_bound_m_s2']*config['dt_s']
                command=np.clip(np.clip(command,-bound,bound),previous-rate,previous+rate)
                solve=time.perf_counter()-begin
                error=float(np.linalg.norm(position-desired));gap=clearance(position,config)
                rows.append([t,*position,*desired,*velocity,*command,error,gap,solve,iterations,1])
                # Independent plant, with ideal state returned to the laboratory controller.
                velocity+=(command-velocity)*(1-math.exp(-config['dt_s']/config['actuator_tau_s']))
                disturbance=rng.normal(0,config['velocity_disturbance_std_m_s'],2)
                position+=(velocity+disturbance)*config['dt_s'];previous=command
            terminal_desired,_=reference.at(final_sim_s)
            rows.append([final_sim_s,*position,*terminal_desired,*velocity,*previous,float(np.linalg.norm(position-terminal_desired)),clearance(position,config),0.,0,0])
            data=np.array(rows);filename=f'{controller}_seed{seed}.csv';np.savetxt(output/filename,data,delimiter=',',header='t,x,y,reference_x,reference_y,vx,vy,command_x,command_y,error_m,clearance_m,solve_wall_s,iterations,command_applied')
            metrics={'controller':controller,'seed':seed,'trace':filename,'tracking_rms_m':float(np.sqrt(np.mean(data[:,9]**2))),'tracking_max_m':float(data[:,9].max()),'terminal_error_m':float(np.linalg.norm(data[-1,1:3]-config['goal'])),'collision_samples':int((data[:,10]<0).sum()),'minimum_clearance_m':float(data[:,10].min()),'actual_path_length_m':float(np.linalg.norm(np.diff(data[:,1:3],axis=0),axis=1).sum()),'controller_mean_wall_s':float(data[:-1,11].mean()),'controller_p95_wall_s':float(np.quantile(data[:-1,11],.95)),'wall_s':time.perf_counter()-wall,'process_cpu_s':time.process_time()-cpu}
            metrics['pass']=metrics['tracking_rms_m']<=config['criteria']['tracking_rms_m'] and metrics['terminal_error_m']<=config['criteria']['terminal_error_m'] and metrics['collision_samples']==0
            result['runs'].append(metrics);traces[(controller,seed)]=data
    result['repeat_tracking_rms_std_m']={c:float(np.std([r['tracking_rms_m'] for r in result['runs'] if r['controller']==c])) for c in ['feedforward_p','mpc']}
    result['status']='PASS_WITH_LIMITS' if planning<=config['criteria']['planning_wall_s'] and all(r['pass'] for r in result['runs']) and all(x<=config['criteria']['repeat_tracking_rms_std_m'] for x in result['repeat_tracking_rms_std_m'].values()) else 'FAIL'
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,ax=plt.subplots(1,2,figsize=(11,4))
    for a,b,c,d in config['obstacles']:ax[0].add_patch(Rectangle((a,b),c-a,d-b,color='.4'))
    ax[0].plot(path[:,0],path[:,1],'k--',label='A* + visibility path')
    for (controller,seed),data in traces.items():
        if seed==0:ax[0].plot(data[:,1],data[:,2],label=controller);ax[1].plot(data[:,0],data[:,9],label=controller)
    ax[0].set(xlim=config['bounds'][::2],ylim=config['bounds'][1::2],xlabel='x (m)',ylabel='y (m)',aspect='equal');ax[1].set(xlabel='simulation time (s)',ylabel='tracking error (m)')
    for a in ax:a.legend();a.grid()
    fig.tight_layout();fig.savefig(output/'navigation.png',dpi=160);fig.savefig(output/'navigation.pdf');plt.close(fig)
    (output/'RESULT.json').write_text(json.dumps(result,indent=2)+'\n');return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    config=json.loads((ROOT/'config/unarmed_navigation_experiment.json').read_text());r=experiment(config,args.output);print(json.dumps(r,indent=2));raise SystemExit(0 if r['status']=='PASS_WITH_LIMITS' else 1)
