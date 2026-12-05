"""Relocation must never rewrite provenance, pinned assets or shared files."""
import json
import os
from pathlib import Path
import shutil
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[1]
OLD = ('/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/'
       'Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3')


def project(tmp_path):
    root = tmp_path / 'project'
    root.mkdir()
    (root / 'config').mkdir()
    shutil.copy2(ROOT / 'RELOCATE_PROJECT.sh', root / 'RELOCATE_PROJECT.sh')
    return root


def put(root, relative, text=OLD + '/resource\n'):
    path = root / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    return path


def relocate(root):
    return subprocess.run(['bash', str(root / 'RELOCATE_PROJECT.sh'), str(root),
                           str(root / 'assets/external')],
                          capture_output=True, text=True, timeout=10)


def test_relocation_changes_only_active_configuration_and_scenes(tmp_path):
    root = project(tmp_path)
    active = [put(root, name) for name in (
        'scenes/scene.usda', 'models/robot.urdf', 'config/runtime.rviz',
        'ros2_ws/src/sentry_slam/config/slam.yaml')]
    protected = [put(root, name) for name in (
        'runs/old/RESULT.json', 'reports/HISTORY.md', 'README.md',
        'manifests/V016_ASSET_MANIFEST.json', 'project_memory/CHECKPOINT.json',
        'assets/external/robot/base.usda', 'maps/formal/map_manifest.json',
        'baseline_v015_2/scenes/frozen.usda', 'ros2_ws/build/pkg/config.yaml',
        'ros2_ws/install/pkg/config.yaml', 'build/output.yaml', 'install/output.yaml',
        'config/calibration/dataset.json', 'config/SENSOR_HARDWARE_PARAMETERS.json',
        'config/human_review_authority.json', 'scenes/archive/old.usda',
        'models/rviz_visual/high/frozen.usda', 'tools/history.py')]
    before = {path: path.read_bytes() for path in protected}
    result = relocate(root)
    assert result.returncode == 0, result.stderr
    assert all(OLD not in p.read_text() for p in active)
    assert all(p.read_bytes() == data for p, data in before.items())


def test_relocation_does_not_follow_file_or_directory_symlinks(tmp_path):
    root = project(tmp_path)
    outside = put(tmp_path, 'outside/source.usda')
    scene = put(root, 'scenes/keep.usda')
    (root / 'scenes/link.usda').symlink_to(outside)
    (root / 'models').symlink_to(outside.parent, target_is_directory=True)
    before = outside.read_bytes()
    result = relocate(root)
    assert result.returncode == 0, result.stderr
    assert outside.read_bytes() == before
    assert (root / 'scenes/link.usda').is_symlink()
    assert OLD not in scene.read_text()


def test_relocation_replaces_hardlinked_active_file_without_changing_frozen_copy(tmp_path):
    root = project(tmp_path)
    frozen = put(tmp_path, 'frozen/robot.urdf')
    (root / 'models').mkdir()
    active = root / 'models/robot.urdf'
    os.link(frozen, active)
    before = frozen.read_bytes()
    result = relocate(root)
    assert result.returncode == 0, result.stderr
    assert frozen.read_bytes() == before
    assert OLD not in active.read_text()
    assert active.stat().st_ino != frozen.stat().st_ino


@pytest.mark.parametrize('relative', ['config/paths.local.yaml', '.env.local.example'])
def test_relocation_rejects_symlink_generated_destination_before_changes(tmp_path, relative):
    root = project(tmp_path)
    scene = put(root, 'scenes/scene.usda')
    outside = put(tmp_path, 'outside.txt')
    (root / relative).symlink_to(outside)
    before = outside.read_bytes()
    result = relocate(root)
    assert result.returncode != 0
    assert outside.read_bytes() == before
    assert scene.read_text() == OLD + '/resource\n'


def test_relocation_does_not_rehash_external_scene_or_touch_config_symlink(tmp_path):
    root = project(tmp_path)
    external = put(tmp_path, 'pinned/scene.usda')
    payload = {'scene': str(external), 'scene_sha256': 'frozen-marker'}
    config = put(root, 'config/S_ROS_FUSION_01_V014_2.json', json.dumps(payload))
    result = relocate(root)
    assert result.returncode == 0, result.stderr
    assert json.loads(config.read_text())['scene_sha256'] == 'frozen-marker'


def test_relocation_preserves_symlink_runtime_config(tmp_path):
    root = project(tmp_path)
    outside = put(tmp_path, 'pinned/config.json', json.dumps({'scene': OLD + '/scene.usda'}))
    (root / 'config/S_ROS_FUSION_01_V014_2.json').symlink_to(outside)
    before = outside.read_bytes()
    result = relocate(root)
    assert result.returncode == 0, result.stderr
    assert outside.read_bytes() == before
    assert (root / 'config/S_ROS_FUSION_01_V014_2.json').is_symlink()


def test_relocation_refreshes_only_local_runtime_scene_digest_and_is_repeatable(tmp_path):
    import hashlib
    root = project(tmp_path)
    scene = put(root, 'scenes/scene.usda')
    config = put(root, 'config/S_ROS_FUSION_01_V014_2.json', json.dumps({
        'scene': OLD + '/scenes/scene.usda', 'scene_sha256': 'old',
    }))
    first = relocate(root)
    assert first.returncode == 0, first.stderr
    payload = json.loads(config.read_text())
    assert payload['scene'] == str(scene)
    assert payload['scene_sha256'] == hashlib.sha256(scene.read_bytes()).hexdigest()
    before = {p: p.read_bytes() for p in (scene, config)}
    second = relocate(root)
    assert second.returncode == 0, second.stderr
    assert all(p.read_bytes() == value for p, value in before.items())
