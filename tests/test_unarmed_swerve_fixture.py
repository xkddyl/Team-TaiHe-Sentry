import json
from pathlib import Path
import numpy as np
import pytest
from tools.unarmed_swerve_experiment import fixture_geometry, independent_forward
from tools.swerve_kinematics import SwerveKinematics
ROOT=Path(__file__).resolve().parents[1]
CONFIG=json.loads((ROOT/'config/unarmed_swerve_experiment.json').read_text())

def test_symmetric_fixture_independent_velocity_oracle():
    geometry=fixture_geometry(CONFIG); k=SwerveKinematics(geometry)
    for case in CONFIG['cases']:
        desired=np.array(case['twist']);cmd=k.inverse(desired,np.zeros(4))
        actual=independent_forward(cmd.steer_rad,cmd.wheel_rad_s,geometry)
        assert np.max(np.abs(actual-desired))<CONFIG['criteria']['numerical_vector_error_m_s']
        assert np.allclose(k.forward(cmd.steer_rad,cmd.wheel_rad_s)['twist'],actual,atol=1e-9)

try:
    from pxr import UsdPhysics,UsdGeom,Gf
except ImportError:
    HAS_USD=False
else:
    HAS_USD=True

@pytest.mark.skipif(not HAS_USD,reason='existing Isaac Python offline USD required')
def test_fixture_joints_connect_distinct_rigid_bodies_at_same_world_anchor():
    from tools.unarmed_swerve_experiment import make_stage
    stage=make_stage(CONFIG,structural_only=True); count=0
    for prim in stage.Traverse():
        if not prim.IsA(UsdPhysics.Joint):continue
        count+=1;j=UsdPhysics.Joint(prim);anchors=[]
        for rel,pos in [(j.GetBody0Rel(),j.GetLocalPos0Attr()),(j.GetBody1Rel(),j.GetLocalPos1Attr())]:
            targets=rel.GetTargets();assert len(targets)==1
            body=stage.GetPrimAtPath(targets[0])
            assert body and body.HasAPI(UsdPhysics.RigidBodyAPI)
            assert not body.IsA(UsdPhysics.Joint) and body.GetPath()!=prim.GetPath()
            m=UsdGeom.Xformable(body).ComputeLocalToWorldTransform(0)
            anchors.append(np.array(m.Transform(Gf.Vec3d(pos.Get()))))
        assert np.linalg.norm(anchors[0]-anchors[1])<1e-6
    assert count==8

@pytest.mark.skipif(not HAS_USD,reason='existing Isaac Python offline USD required')
def test_flat_support_surface_has_one_collider_and_legacy_box_is_reproducible():
    from tools.unarmed_swerve_experiment import make_stage
    stage=make_stage(CONFIG,structural_only=True)
    ground=stage.GetPrimAtPath('/Lab/GroundPlane')
    assert ground.IsA(UsdGeom.Plane) and ground.HasAPI(UsdPhysics.CollisionAPI)
    assert UsdGeom.Plane(ground).GetAxisAttr().Get()=='Z'
    assert UsdGeom.Xformable(ground).ComputeLocalToWorldTransform(0).ExtractTranslation()==Gf.Vec3d(0)
    assert not stage.GetPrimAtPath('/Lab/Ground/Shape').HasAPI(UsdPhysics.CollisionAPI)
    old=make_stage(CONFIG,structural_only=True,ground_collider='box')
    assert old.GetPrimAtPath('/Lab/Ground/Shape').HasAPI(UsdPhysics.CollisionAPI)
    assert not old.GetPrimAtPath('/Lab/GroundPlane')

class FakeLayer:
    def __init__(self, name, path=''):
        self.identifier, self.realPath, self.anonymous = name, path, not bool(path)
        self.text = name
        self.dirty = False
    def ExportToString(self): return self.text
    def ImportFromString(self, text): self.text = text; return True

class FakeStage:
    def __init__(self):
        self.root = FakeLayer('root', '/saved.usda')
        self.session = FakeLayer('session')
        self.layers = [self.session, self.root]
    def GetRootLayer(self): return self.root
    def GetSessionLayer(self): return self.session
    def GetLayerStack(self): return self.layers

@pytest.mark.parametrize('fault', ['anonymous', 'sublayer'])
def test_original_snapshot_rejects_unsupported_scene_before_switch(fault):
    from tools.unarmed_swerve_experiment import original_snapshot
    stage = FakeStage()
    if fault == 'anonymous': stage.root.realPath = ''; stage.root.anonymous = True
    else:
        stage.layers.append(FakeLayer('sub', '/sub.usda'))
        stage.layers[-1].dirty = True
    with pytest.raises(RuntimeError): original_snapshot(stage)

@pytest.mark.parametrize('fault', ['event_io', 'receipt_io', 'reopen_exception', 'reopen_false', 'changed_sublayer', 'none'])
def test_cleanup_attempts_stop_and_reopen_despite_io_and_records_failure(tmp_path, monkeypatch, fault):
    import asyncio
    from types import SimpleNamespace
    from tools.unarmed_swerve_experiment import original_snapshot, restore_original
    stage = FakeStage(); stage.layers.append(FakeLayer('sub', '/sub.usda'))
    path, layers = original_snapshot(stage); calls = []
    async def update(): calls.append('update')
    async def reopen(path):
        calls.append('reopen')
        if fault == 'changed_sublayer': stage.layers[-1].text = 'changed'
        if fault == 'reopen_exception': raise RuntimeError('injected reopen failure')
        return fault != 'reopen_false', 'injected result'
    def event(name):
        calls.append(name)
        if fault == 'event_io': raise OSError('injected event write failure')
    write_text = Path.write_text
    def write(self, *args, **kwargs):
        if fault == 'receipt_io' and self.name == 'PRE_RESTORE.json': raise OSError('injected receipt write failure')
        return write_text(self, *args, **kwargs)
    monkeypatch.setattr(Path, 'write_text', write)
    timeline = SimpleNamespace(stop=lambda: calls.append('stop'), is_stopped=lambda: True,
                               set_start_time=lambda t: None, set_end_time=lambda t: None, set_looping=lambda t: None)
    result = {'execution': 'COMPLETED', 'errors': []}
    asyncio.run(restore_original(SimpleNamespace(open_stage_async=reopen, get_stage=lambda: stage),
                  timeline, SimpleNamespace(next_update_async=update), tmp_path, result,
                  path, layers, (0, 10, False), event, SimpleNamespace(close=lambda: calls.append('close'))))
    assert calls.index('stop') < calls.index('reopen')
    saved = json.loads((tmp_path/'EXECUTION.json').read_text())
    assert saved['fixture_timeline_stopped'] is True
    assert saved['execution'] == ('COMPLETED' if fault == 'none' else 'FAIL')
    assert saved['original_stage_restored'] == (fault not in ['reopen_exception','reopen_false'])
    assert saved['original_all_layers_content_unchanged'] == (fault not in ['reopen_exception', 'reopen_false', 'changed_sublayer'])
    if fault != 'none': assert saved['errors']
