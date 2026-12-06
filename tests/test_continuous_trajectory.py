import numpy as np
import pytest
from tools.continuous_trajectory import MinimumJerkTrajectory


def test_single_segment_closed_form_and_cost():
    tr=MinimumJerkTrajectory([[0,0],[1,0]],[2])
    np.testing.assert_allclose(tr.coefficients[0,:,0],[0,0,0,10,-15,6],atol=1e-10)
    assert tr.jerk_cost==pytest.approx(720/2**5)
    assert tr.peak_speed()==pytest.approx(1.875/2)


def test_global_continuity_derivatives_and_independent_quadrature():
    tr=MinimumJerkTrajectory([[0,0],[.5,.3],[1,0]],[2,3])
    for d in range(5):np.testing.assert_allclose(tr.segment(0,1,d),tr.segment(1,0,d),atol=1e-9)
    for t in [0,tr.knots[-1]]:
        for d in (1,2):np.testing.assert_allclose(tr.derivative(t,d),0,atol=1e-10)
    for d in range(4):
        t=.8;h=1e-5
        np.testing.assert_allclose((tr.derivative(t+h,d)-tr.derivative(t-h,d))/(2*h),tr.derivative(t,d+1),rtol=1e-7,atol=1e-8)
    x,w=np.polynomial.legendre.leggauss(4)
    cost=sum(T/2*sum(weight*np.dot(tr.segment(k,(s+1)/2,3),tr.segment(k,(s+1)/2,3)) for s,weight in zip(x,w)) for k,T in enumerate(tr.durations))
    assert cost==pytest.approx(tr.jerk_cost,rel=1e-9)
    independent=sum(720*np.sum(delta**2)/T**5 for delta,T in zip(np.diff(tr.path,axis=0),tr.durations))
    assert tr.jerk_cost<independent
    assert np.linalg.norm(tr.segment(0,1,1))>.01


def test_time_scaling_and_invalid_input():
    a=MinimumJerkTrajectory([[0,0],[1,0]],[2]);b=MinimumJerkTrajectory([[0,0],[1,0]],[4])
    assert b.jerk_cost==pytest.approx(a.jerk_cost/32)
    assert b.peak_speed()==pytest.approx(a.peak_speed()/2)
    with pytest.raises(ValueError):MinimumJerkTrajectory([[0,0],[1,0]],[0])


def test_measured_velocity_integration_constant_twist():
    from tools.chassis_feedback_analysis import integrate_body
    t=np.array([0.,.02,.05,.1]);v=np.tile([1.,0.,0.],(len(t),1))
    for method in ('right','left','trapezoid'):
        np.testing.assert_allclose(integrate_body(t,v,method)[:,0],t,atol=1e-12)
    with pytest.raises(ValueError):integrate_body([0,.1,.05],v[:3],'right')
