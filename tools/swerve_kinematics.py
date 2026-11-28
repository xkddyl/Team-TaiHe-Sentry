"""Measured four-wheel swerve geometry. All angles/rates are radians/rad/s.

No engine, ROS or hardware imports. Joint rates act on wheel rigid bodies,
not motors. Unknown motor gearing is deliberately never inferred.
"""
from dataclasses import dataclass
import numpy as np

def wrap(x):return (np.asarray(x)+np.pi)%(2*np.pi)-np.pi
def rotate(v,a,q):
    v=np.asarray(v,float);a=np.asarray(a,float)
    return v*np.cos(q)+np.cross(a,v)*np.sin(q)+a*np.dot(a,v)*(1-np.cos(q))
def unwrap_sample(previous,wrapped):return float(previous+wrap(wrapped-previous))

@dataclass
class WheelCommand:
    steer_rad: np.ndarray
    wheel_rad_s: np.ndarray
    applied_twist: np.ndarray
    scale: float
    alignment_error_rad: np.ndarray

class SwerveKinematics:
    def __init__(self,config):
        self.config=config;self.w=config['wheels']
        if len(self.w)!=4 or [w['side'] for w in self.w]!=['fl','fr','rl','rr']:raise ValueError('Ordered wheel identities must be fl, fr, rl, rr')
        for w in self.w:
            for name in ['center_control','pivot_control','steer_axis_control','wheel_axis_control']:
                a=np.asarray(w[name],float)
                if a.shape!=(3,) or not np.isfinite(a).all():raise ValueError('Nonfinite/invalid measured vector '+name)
            for name in ['steer_axis_control','wheel_axis_control']:
                if abs(np.linalg.norm(w[name])-1)>1e-5:raise ValueError('Axis must be unit')
            if abs(w['steer_axis_control'][2])<.95:raise ValueError('Planar projection invalid for steering tilt')
            if not .005<w['radius_m']<.5:raise ValueError('Invalid rolling radius')
            if not w['lower_rad']<w['upper_rad']:raise ValueError('Invalid steering limits')
            if not np.isfinite(w['max_wheel_rate_rad_s']) or w['max_wheel_rate_rad_s']<=0:raise ValueError('Invalid wheel speed limit')
            if w.get('wheel_joint_to_wheel_ratio')!=1:raise ValueError('This interface is the wheel joint; motor gearing must use a separate calibrated adapter')
        ps=np.array([w['pivot_control'][:2] for w in self.w]);A=np.vstack([[[1,0,-y],[0,1,x]] for x,y in ps])
        if np.linalg.matrix_rank(A)!=3 or np.linalg.cond(A)>1000:raise ValueError('Degenerate wheel geometry')

    def state(self,i,q):
        w=self.w[i];a=np.array(w['steer_axis_control']);pivot=np.array(w['pivot_control'])
        p=pivot+rotate(np.array(w['center_control'])-pivot,a,float(q));axle=rotate(w['wheel_axis_control'],a,float(q))
        d=np.cross(axle,[0.,0.,1.]);norm=np.linalg.norm(d)
        if norm<.1:raise ValueError('Wheel axle near vertical, no planar rolling direction')
        return p,d/norm

    def heading(self,i,q):
        _,d=self.state(i,q);return float(np.arctan2(d[1],d[0]))

    def inverse(self,twist,current_steer,*,alignment_gate=False,align_threshold=.12):
        t=np.asarray(twist,float);current=np.asarray(current_steer,float)
        if t.shape!=(3,) or current.shape!=(4,) or not np.isfinite(t).all() or not np.isfinite(current).all():raise ValueError('Invalid command or feedback')
        feedback_tolerance=float(self.config.get('steer_feedback_solver_tolerance_rad',0.02))
        if feedback_tolerance<0 or feedback_tolerance>0.05:raise ValueError('Invalid steer feedback solver tolerance')
        qs=[];rates=[]
        for i,w in enumerate(self.w):
            lo,hi=w['lower_rad'],w['upper_rad'];qcur=float(current[i])
            if qcur<lo-feedback_tolerance or qcur>hi+feedback_tolerance:raise ValueError('Actual steer feedback outside mechanical limits')
            qcur=float(np.clip(qcur,lo,hi))
            p,_=self.state(i,qcur);vel=t[:2]+t[2]*np.array([-p[1],p[0]])
            if np.linalg.norm(vel)<1e-10:qs.append(qcur);rates.append(0.);continue
            desired=np.arctan2(vel[1],vel[0]);sign=np.sign(w['steer_axis_control'][2]);zero=self.heading(i,0)
            candidates=[]
            for reverse in [0,1]:
                base=float(wrap(desired-zero+reverse*np.pi))/sign
                for turn in [-1,0,1]:
                    q=base+turn*2*np.pi
                    if q<lo-.05 or q>hi+.05:continue
                    # Wheel centre rotates around its actual steer pivot. Solve
                    # heading and velocity at that q, rather than freezing p_i.
                    for _ in range(20):
                        p,d=self.state(i,q);v=t[:2]+t[2]*np.array([-p[1],p[0]])
                        if np.linalg.norm(v)<1e-12:break
                        def error(qq):
                            pp,dd=self.state(i,qq);vv=t[:2]+t[2]*np.array([-pp[1],pp[0]])
                            return float(wrap(np.arctan2(dd[1],dd[0])-np.arctan2(vv[1],vv[0])-reverse*np.pi))
                        err=error(q)
                        if abs(err)<1e-12:break
                        derivative=float(wrap(error(q+1e-5)-error(q-1e-5)))/(2e-5)
                        if abs(derivative)<1e-8:break
                        q-=float(np.clip(err/derivative,-.25,.25))
                    if not lo-1e-10<=q<=hi+1e-10:continue
                    q=float(np.clip(q,lo,hi));p,d=self.state(i,q);v=t[:2]+t[2]*np.array([-p[1],p[0]])
                    if abs(np.cross(np.r_[v,0],d)[2])>1e-9:continue
                    rate=float(np.dot(v,d[:2])/w['radius_m'])
                    if all(abs(q-c[0])>1e-7 for c in candidates):candidates.append((q,rate))
            if not candidates:raise ValueError('No safe steer solution inside literal mechanical limits')
            q,rate=min(candidates,key=lambda c:abs(c[0]-qcur));qs.append(q);rates.append(rate)
        qs=np.array(qs);rates=np.array(rates)
        scale=min(1.,*[(w['max_wheel_rate_rad_s']/abs(v)) if abs(v)>1e-12 else 1. for w,v in zip(self.w,rates)])
        rates*=scale;error=qs-current
        if alignment_gate:
            # Feedback gating, not target gating: a target does not prove the
            # wheel has reached it. Keep all wheels stopped until all modules
            # align, otherwise partial wheel drive introduces uncontrolled yaw.
            if np.any(np.abs(error)>align_threshold):
                rates[:]=0
            else:
                rates*=np.maximum(0,np.cos(error))
        return WheelCommand(qs,rates,t*scale,float(scale),error)

    def forward(self,steer_rad,wheel_rad_s,valid=None):
        q=np.asarray(steer_rad,float);rates=np.asarray(wheel_rad_s,float)
        if q.shape!=(4,) or rates.shape!=(4,):raise ValueError('Expected four wheel feedback values')
        valid=np.ones(4,bool) if valid is None else np.asarray(valid,bool)
        if valid.shape!=(4,):raise ValueError('Expected four wheel-valid flags')
        valid=valid&np.isfinite(q)&np.isfinite(rates)
        if valid.sum()<3:raise ValueError('At least three valid wheels needed for diagnostic reconstruction')
        A=[];b=[];indices=[]
        for i,w in enumerate(self.w):
            if not valid[i]:continue
            p,d=self.state(i,q[i]);A.extend([[1,0,-p[1]],[0,1,p[0]]]);b.extend(d[:2]*rates[i]*w['radius_m']);indices.append(i)
        A=np.array(A);b=np.array(b)
        if np.linalg.matrix_rank(A)!=3:raise ValueError('Rank-deficient actual feedback geometry')
        twist=np.linalg.lstsq(A,b,rcond=None)[0];res=(A@twist-b).reshape(-1,2);rr=np.full(4,np.nan)
        rr[indices]=np.linalg.norm(res,axis=1)
        return dict(twist=twist,residuals_m_s=rr,rms_m_s=float(np.sqrt(np.mean(res**2))),condition=float(np.linalg.cond(A)),valid_wheels=indices,degraded=bool(valid.sum()<4))

    def single_wheel_fault(self,q,rates,threshold=.005):
        fits=[]
        for omitted in range(4):
            valid=np.ones(4,bool);valid[omitted]=False;f=self.forward(q,rates,valid)
            fits.append((f['rms_m_s'],omitted,f))
        by_wheel=[x[0] for x in fits];fits.sort(key=lambda a:a[0]);allfit=self.forward(q,rates)
        suspect=fits[0][1] if allfit['rms_m_s']>threshold and fits[0][0]<threshold*.2 else None
        return dict(suspect_wheel=suspect,full_rms_m_s=allfit['rms_m_s'],leave_one_out_rms_m_s=by_wheel,ranked_omitted_wheel_indices=[x[1] for x in fits])

def motor_rates_from_joint_rates(rates,motor_ratios=None):
    if motor_ratios is None or any(x is None for x in motor_ratios):raise ValueError('Motor gearing/signs unknown; no hardware conversion authorized')
    return np.asarray(rates)*np.asarray(motor_ratios)
