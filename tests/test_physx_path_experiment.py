import json,math
from pathlib import Path
import numpy as np
import pytest
from tools.physx_path_experiment import advance_odometry,feedback_command,build_course,source_module
ROOT=Path(__file__).resolve().parents[1]
CONFIG=json.loads((ROOT/'config/physx_path_experiment.json').read_text())

def test_wheel_odometry_and_body_command_frames():
    p=advance_odometry([0,0,math.pi/2],[1,0,0],.1)
    np.testing.assert_allclose(p,[0,.1,math.pi/2],atol=1e-12)
    u=feedback_command(np.array([0,0,math.pi/2]),[0,0],[1,0],CONFIG)
    np.testing.assert_allclose(u,[0,-.2,-.3],atol=1e-12)
    with pytest.raises(ValueError):advance_odometry([0,0,0],[1,0,0],-.1)

def test_reference_is_clear_for_full_fixture_envelope():
    nav,_=source_module('unarmed_navigation_experiment.py');p,_,_=nav.astar(CONFIG)
    assert all(nav.clear_segment(a,b,CONFIG,CONFIG['planning_margin_m']) for a,b in zip(p[:-1],p[1:]))
    np.testing.assert_allclose(p[0],CONFIG['start']);np.testing.assert_allclose(p[-1],CONFIG['goal'])
    assert nav.Reference(p,CONFIG['reference_peak_speed_m_s']).knots[-1]+CONFIG['goal_hold_s']+CONFIG['settle_s']+CONFIG['stop_s']<CONFIG['max_sim_s']

def test_course_keeps_physical_obstacle_and_no_ros_graphs():
    pxr=pytest.importorskip('pxr');from pxr import UsdPhysics,UsdGeom
    fixture,_=source_module('unarmed_swerve_experiment.py');nav,_=source_module('unarmed_navigation_experiment.py')
    path,_,_=nav.astar(CONFIG);stage=build_course(CONFIG,fixture,json.loads((ROOT/CONFIG['fixture_config']).read_text()),path,structural_only=True)
    p=stage.GetPrimAtPath('/Lab/Obstacles/block_0')
    assert p.HasAPI(UsdPhysics.CollisionAPI) and not p.HasAPI(UsdPhysics.RigidBodyAPI)
    assert stage.GetPrimAtPath('/Lab/GroundPlane').HasAPI(UsdPhysics.CollisionAPI)
    assert not stage.GetPrimAtPath('/Lab/PlannedPath').HasAPI(UsdPhysics.CollisionAPI)
    assert not any('Graph' in p.GetTypeName() for p in stage.Traverse())

def test_stop_receipt_must_match_actual_samples():
    from tools.physx_path_experiment import phase_covered
    rows=[{'sim_s':1+i*.05,'phase_s':i*.05} for i in range(40)]
    receipt={'samples':40,'start_sim_s':1.,'end_sim_s':3.}
    assert phase_covered(rows,[receipt],2.,.1)
    assert not phase_covered(rows,[dict(receipt,samples=39)],2.,.1)
    assert not phase_covered(rows,[dict(receipt,start_sim_s=.5)],2.,.1)
    assert not phase_covered(rows,[],2.,.1)

def test_contact_classification_requires_ground_actor():
    from tools.physx_path_experiment import contact_kind
    assert contact_kind(['/Lab/wheel_fl','/Lab/GroundPlane'])=='ground'
    assert contact_kind(['/Lab/wheel_fl','/Lab/Chassis'])=='other'
    assert contact_kind(['/Lab/wheel_fl','/Lab/Obstacles/block_0'])=='obstacle'
