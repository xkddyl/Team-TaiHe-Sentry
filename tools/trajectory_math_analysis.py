"""Independent analytical comparison of fixed-time Trajectory Optimization."""
import argparse,json
from pathlib import Path
import numpy as np
from tools.continuous_trajectory import MinimumJerkTrajectory,basis
from tools.physx_path_experiment import source_module


def main(output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    c=json.loads(Path('config/chassis_continuous_trajectory.json').read_text());nav,_=source_module('unarmed_navigation_experiment.py');p,_,_=nav.astar(c);old=nav.Reference(p,c['reference_peak_speed_m_s']);new=MinimumJerkTrajectory(p,old.durations)
    coefficients=np.zeros((len(old.durations),6,2));coefficients[:,0]=p[:-1]
    for k in range(len(old.durations)):
        for j,a in [(3,10),(4,-15),(5,6)]:coefficients[k,j]=a*(p[k+1]-p[k])
    def independent(t,d):
        k=min(len(old.durations)-1,max(0,np.searchsorted(old.knots,t,side='right')-1));return basis((t-old.knots[k])/old.durations[k],d,old.durations[k])@coefficients[k]
    ts=np.linspace(0,new.knots[-1],4001);curves={}
    for label,fn in [('independent',independent),('global',new.derivative)]:
        values=[np.array([fn(t,d) for t in ts]) for d in range(4)];curves[label]=values
        np.savetxt(output/f'{label}_derivatives.csv',np.c_[ts,*values],delimiter=',',header='t_s,x,y,vx,vy,ax,ay,jx,jy')
    jumps={}
    for label,coeff in [('independent',coefficients),('global',new.coefficients)]:
        jumps[label]={str(d):max(float(np.linalg.norm(basis(1,d,old.durations[k])@coeff[k]-basis(0,d,old.durations[k+1])@coeff[k+1])) for k in range(len(old.durations)-1)) for d in range(5)}
    result={'fixed_duration_s':float(new.knots[-1]),'global_jerk_cost_m2_s5':new.jerk_cost,'independent_jerk_cost_m2_s5':float(sum(720*np.sum(delta**2)/T**5 for delta,T in zip(np.diff(p,axis=0),old.durations))),'internal_derivative_jumps':jumps,'global_peak_speed_m_s':new.peak_speed(),'global_internal_knot_speeds':[float(np.linalg.norm(new.derivative(t,1))) for t in new.knots[1:-1]],'constraint_residual':new.constraint_residual,'stationarity_residual':new.stationarity_residual,'scope':'Dense equality-constrained fixed-time minimum jerk, not MINCO; C4 at internal knots, only C2 where joined to stationary endpoint holds.'}
    (output/'MATH.json').write_text(json.dumps(result,indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg');import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(12,7))
    for label,values in curves.items():
        axes[0,0].plot(values[0][:,0],values[0][:,1],label=label)
        for ax,v,title in zip([axes[0,1],axes[1,0],axes[1,1]],values[1:],['speed (m/s)','acceleration (m/s2)','jerk (m/s3)']):ax.plot(ts,np.linalg.norm(v,axis=1),label=label);ax.set(xlabel='reference time (s)',ylabel=title)
    axes[0,0].set(xlabel='x (m)',ylabel='y (m)',aspect='equal')
    for ax in axes.flat:ax.legend();ax.grid(alpha=.3)
    fig.tight_layout();fig.savefig(output/'trajectory_derivatives.png',dpi=160);fig.savefig(output/'trajectory_derivatives.pdf');plt.close(fig)
    print(json.dumps(result,indent=2))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True);main(parser.parse_args().output)
