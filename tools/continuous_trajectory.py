"""Fixed-time global minimum-jerk polynomials; dense equality QP, not MINCO."""
import math
import numpy as np
from numpy.polynomial import polynomial as poly


def basis(s, derivative, duration):
    return np.array([0. if j<derivative else math.factorial(j)/math.factorial(j-derivative)*s**(j-derivative)/duration**derivative for j in range(6)])


class MinimumJerkTrajectory:
    def __init__(self, path, durations):
        self.path=np.asarray(path,float);self.durations=np.asarray(durations,float)
        n=len(self.durations)
        if self.path.shape!=(n+1,2) or n<1 or not np.isfinite(self.path).all() or not np.isfinite(self.durations).all() or np.any(self.durations<=0):
            raise ValueError('Require finite 2D waypoints and positive segment times')
        self.knots=np.r_[0,np.cumsum(self.durations)]
        Q=np.zeros((6*n,6*n));A=[];B=[]
        for k,T in enumerate(self.durations):
            for i in range(3,6):
                for j in range(3,6):
                    Q[6*k+i,6*k+j]=math.factorial(i)/math.factorial(i-3)*math.factorial(j)/math.factorial(j-3)/(i+j-5)/T**5
            for s,p in [(0,self.path[k]),(1,self.path[k+1])]:
                row=np.zeros(6*n);row[k*6:(k+1)*6]=basis(s,0,T);A.append(row);B.append(p)
        for d in (1,2):
            for k,s in [(0,0),(n-1,1)]:
                row=np.zeros(6*n);row[k*6:(k+1)*6]=basis(s,d,self.durations[k]);A.append(row);B.append([0,0])
            for k in range(n-1):
                row=np.zeros(6*n);row[k*6:(k+1)*6]=basis(1,d,self.durations[k]);row[(k+1)*6:(k+2)*6]=-basis(0,d,self.durations[k+1]);A.append(row);B.append([0,0])
        A=np.array(A);B=np.array(B);scale=np.max(np.abs(Q));Qscaled=Q/scale
        K=np.block([[Qscaled,A.T],[A,np.zeros((len(A),len(A)))]])
        solution=np.linalg.solve(K,np.vstack([np.zeros((6*n,2)),B]));c=solution[:6*n]
        self.coefficients=c.reshape(n,6,2)
        self.constraint_residual=float(np.max(np.abs(A@c-B)))
        self.stationarity_residual=float(np.max(np.abs(Qscaled@c+A.T@solution[6*n:])))
        if max(self.constraint_residual,self.stationarity_residual)>1e-7:raise RuntimeError('NUMERICAL_FAILURE: KKT residual')
        self.jerk_cost=float(np.sum(c*(Q@c)))

    def segment(self,k,s,derivative=0):
        return basis(s,derivative,self.durations[k])@self.coefficients[k]

    def derivative(self,t,order=0):
        if not np.isfinite(t) or order not in range(6):raise ValueError('Invalid time or derivative order')
        if t<0:return self.path[0].copy() if order==0 else np.zeros(2)
        if t>self.knots[-1]:return self.path[-1].copy() if order==0 else np.zeros(2)
        k=min(len(self.durations)-1,max(0,np.searchsorted(self.knots,t,side='right')-1))
        return self.segment(k,(t-self.knots[k])/self.durations[k],order)

    def at(self,t):return self.derivative(t),self.derivative(t,1)

    def peak_speed(self):
        """Polynomial stationary points, not a sampled hard upper-bound claim."""
        peak=0.
        for k,T in enumerate(self.durations):
            v=[poly.polyder(self.coefficients[k,:,d])/T for d in range(2)]
            speed2=poly.polyadd(poly.polymul(v[0],v[0]),poly.polymul(v[1],v[1]))
            roots=poly.polyroots(poly.polyder(speed2));candidates=[0.,1.]+[r.real for r in roots if abs(r.imag)<1e-8 and 0<r.real<1]
            peak=max(peak,max(float(np.linalg.norm(self.segment(k,s,1))) for s in candidates))
        return peak
