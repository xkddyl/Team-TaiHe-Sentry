import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from tools import unarmed_navigation_experiment as nav

CONFIG=json.loads((Path(__file__).resolve().parents[1]/'config/unarmed_navigation_experiment.json').read_text())

def reference():
    return nav.Reference(np.array([[0.,0.],[1.,1.]]),.25)

def test_success_flag_cannot_accept_nonfinite_solver_command(monkeypatch):
    monkeypatch.setattr(nav,'minimize',lambda *a,**k: SimpleNamespace(success=True,x=np.full(20,np.nan),nit=1,status=0,message='claimed success',fun=0.))
    with pytest.raises(RuntimeError) as exc:
        nav.MPC(CONFIG).command(np.zeros(2),np.zeros(2),reference(),0.)
    assert exc.value.diagnostics['reason']=='INVALID_SOLUTION'

def test_success_flag_cannot_accept_constraint_violation(monkeypatch):
    monkeypatch.setattr(nav,'minimize',lambda *a,**k: SimpleNamespace(success=True,x=np.full(20,2.),nit=1,status=0,message='claimed success',fun=0.))
    with pytest.raises(RuntimeError) as exc:
        nav.MPC(CONFIG).command(np.zeros(2),np.zeros(2),reference(),0.)
    assert exc.value.diagnostics['reason']=='CONSTRAINT_VIOLATION'

def test_infeasibility_is_distinct_from_iteration_limit():
    with pytest.raises(RuntimeError) as exc:
        nav.MPC(CONFIG).command(np.zeros(2),np.array([2.,0.]),reference(),0.)
    assert exc.value.diagnostics['reason']=='INFEASIBLE_FIRST_STEP'
    with pytest.raises(RuntimeError) as exc:
        nav.MPC(dict(CONFIG,mpc_max_iterations=1)).command(np.zeros(2),np.zeros(2),reference(),1.)
    assert exc.value.diagnostics['reason']=='ITERATION_LIMIT'


def test_evaluation_uses_truth_and_detects_between_sample_collision():
    from tools.navigation_study import evaluate_trace
    c=dict(CONFIG,bounds=[-2,-2,3,3],obstacles=[[.4,-.1,.6,.1]],goal=[1.,0.],robot_radius_m=.1)
    data=np.zeros((2,18));data[:,0]=[0,.05];data[:,1]=[0,1];data[:,3]=100;data[:,5]=[0,1]
    data[0,17]=1
    r=evaluate_trace(data,c)
    assert r['tracking_rms_m']==0. and r['terminal_error_m']==0.
    assert r['collision_samples']==0 and r['collision_segments']==1


def test_polynomial_endpoint_constraints_and_independent_exact_costs(tmp_path):
    from tools.navigation_study import polynomial_study
    p={'reference_study':{'duration_s':2.,'distance_m':1.}}
    results,curves=polynomial_study(p,tmp_path)
    assert results[0]['squared_derivative_integrals']['3']==pytest.approx(720/2**5)
    assert results[1]['squared_derivative_integrals']['4']==pytest.approx(100800/2**7)
    for order,curve in curves:
        np.testing.assert_allclose(curve[[0,-1],1],[0,1],atol=1e-12)
        np.testing.assert_allclose(curve[[0,-1],2:order+1],0,atol=1e-12)
    # Quintic has nonzero endpoint jerk; the feasible endpoint sets differ.
    assert abs(curves[0][1][0,4])>0


def test_delayed_observation_and_disturbance_tape_are_explicit(tmp_path):
    from tools.navigation_study import rollout
    c=dict(CONFIG,start=[0.,0.],goal=[.02,0.],bounds=[-2,-2,2,2],obstacles=[])
    ref=nav.Reference(np.array([[0.,0.],[.02,0.]]),.25)
    model={'name':'test','tau_s':.2,'observation_delay_s':.1,'velocity_bias':[0.,.01]}
    a=rollout(c,model,'feedforward_p',3,ref,tmp_path/'p')
    b=rollout(c,model,'mpc',3,ref,tmp_path/'m')
    assert a['disturbance_tape_sha256']==b['disturbance_tape_sha256']
    data=np.loadtxt(tmp_path/'p.csv',delimiter=',')
    np.testing.assert_array_equal(data[2:,3:5],data[:-2,1:3])
    assert data[-1,17]==0 and data[-1,0]>data[-2,0]
    assert a['terminal_error_m']==pytest.approx(np.linalg.norm(data[-1,1:3]-c['goal']))


def test_deadline_and_state_transition_corruption_cannot_pass(tmp_path):
    from tools.navigation_study import classify_trial,verify_trial,rollout
    c=dict(CONFIG,start=[0.,0.],goal=[.02,0.],bounds=[-2,-2,2,2],obstacles=[])
    model={'name':'test','tau_s':.2,'observation_delay_s':.1,'velocity_bias':[0.,0.]}
    r=rollout(c,model,'feedforward_p',3,nav.Reference(np.array([[0.,0.],[.02,0.]]),.25),tmp_path/'test')
    data=np.loadtxt(tmp_path/'test.csv',delimiter=',')
    assert verify_trial(data,c,model,r)['pass']
    data[2,1]+=.01
    assert not verify_trial(data,c,model,r)['checks']['transitions']
    criteria=dict(tracking_rms_m=.15,terminal_error_m=.1,command_residual_tolerance=1e-6)
    r['deadline_misses']=1
    assert not classify_trial(r,criteria)['checks']['deadline']


def test_plots_use_actual_model_identity_not_previous_stress_label(tmp_path):
    from tools.navigation_study import plot_results
    folder=tmp_path/'open';folder.mkdir()
    (folder/'CONFIG.json').write_text(json.dumps(dict(CONFIG,obstacles=[])))
    np.savetxt(folder/'path.csv',[[0,0],[1,1]],delimiter=',')
    for controller in ['feedforward_p','mpc']:
        np.savetxt(folder/f'new_condition_{controller}_0.csv',np.zeros((2,18)),delimiter=',')
    plot_results({'trials':[{'map':'open','model':'new_condition'}],'paired_differences':[]},[],tmp_path)
    assert (tmp_path/'paths.png').is_file()


def test_first_step_solver_failure_retains_replayable_single_observation(tmp_path):
    from tools.navigation_study import rollout,verify_traces
    folder=tmp_path/'failure';folder.mkdir()
    c=dict(CONFIG,start=[0.,0.],goal=[.02,0.],bounds=[-2,-2,2,2],obstacles=[],mpc_max_iterations=1)
    model={'name':'limited','tau_s':.15,'observation_delay_s':0.,'velocity_bias':[0.,0.]}
    r=rollout(c,model,'mpc',0,nav.Reference(np.array([[0.,0.],[.02,0.]]),.25),folder/'trial')
    assert r['status']=='SOLVER_FAILURE' and r['samples']==1
    r['map']='failure';(folder/'CONFIG.json').write_text(json.dumps(c))
    (tmp_path/'PROTOCOL.json').write_text(json.dumps({'models':[model]}))
    (tmp_path/'RESULT.json').write_text(json.dumps({'trials':[r]}))
    assert verify_traces(tmp_path)['status']=='PASS'  # consistency of a failed run, not controller success
