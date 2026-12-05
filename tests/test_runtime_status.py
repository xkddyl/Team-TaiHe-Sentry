"""Run the production status shell against an isolated read-only observation fixture."""
import json
import os
from pathlib import Path
import shutil
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('mode,missing_node,camera,expected', [
    ('mapping', '/sentry_slam', '0', False),
    ('mapping', '/v014_motion_runtime', '0', False),
    ('mapping', '/sentry_slam_preprocess', '0', False),
    ('mapping', '/sentry_tf_timestamp_bridge', '0', False),
    ('mapping', '', '1', False),
    ('mapping', '', '', False),
    ('mapping', '', 'unknown', False),
    ('mapping', '', '0', True),
    ('fusion', '/sentry_fusion', '1', False),
    ('fusion', '/sentry_tf_timestamp_bridge', '1', False),
    ('fusion', '/sentry_slam_preprocess', '1', False),
    ('fusion', '/sentry_sensor_sync_monitor', '1', False),
    ('fusion', '', '1', True),
])
def test_running_requires_nodes_and_mode_contract(tmp_path, mode, missing_node, camera, expected):
    (tmp_path / 'tools').mkdir()
    (tmp_path / 'runtime').mkdir()
    (tmp_path / 'runtime/mode.json').write_text(json.dumps({'mode': mode, 'backend': 'headless'}))
    shutil.copy2(ROOT / 'CHECK_V015_3_STATUS.sh', tmp_path)
    (tmp_path / 'tools/v015_3_common.sh').write_text('''
V0152_RUNTIME="$ROOT/runtime"
v0152_source_ros() { :; }
v0152_pid_alive() { return 1; }
v0152_port_open() { return 0; }
''')
    (tmp_path / 'tools/gui_link.py').write_text('print(\'{"output": "STAGE: fixture.usda\\nTIMELINE: True"}\')\n')
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    nodes = ['/v014_play_epoch_watcher', '/v014_motion_runtime', '/sentry_slam',
             '/sentry_tf_timestamp_bridge', '/sentry_slam_preprocess']
    if mode != 'mapping':
        nodes += ['/sentry_fusion', '/sentry_sensor_sync_monitor']
    (tmp_path / 'nodes').write_text('\n'.join(n for n in nodes if n != missing_node)+'\n')
    topics = ['/clock', '/sentry/lidar/points', '/sentry/imu', '/sentry/joint_states', '/sentry/odom', '/tf']
    if mode != 'mapping':
        topics += ['/sentry/camera/image_raw', '/sentry/camera/camera_info']
        topics += ['/sentry/fusion/' + suffix for suffix in (
            'lidar_projection/image', 'projection_only/image', 'sparse_depth/image',
            'sparse_depth/mask', 'colored_points', 'camera_visible_points',
            'camera_preview/image', 'camera_preview/camera_info', 'lidar_projection/stats')]
    (tmp_path / 'topics').write_text('\n'.join(topics) + '\n')
    ros = bindir / 'ros2'
    ros.write_text('''#!/bin/bash
case "$1 $2" in
 'node list') cat "$FIXTURE/nodes" ;;
 'topic list') cat "$FIXTURE/topics" ;;
 'topic info') echo "Publisher count: $CAMERA" ;;
esac
''')
    ros.chmod(0o755)
    gpu = bindir / 'nvidia-smi'
    gpu.write_text('#!/bin/sh\nexit 0\n')
    gpu.chmod(0o755)
    proc = subprocess.run(['bash', str(tmp_path / 'CHECK_V015_3_STATUS.sh'), '--json'],
        env={**os.environ, 'PATH': str(bindir)+os.pathsep+os.environ['PATH'],
             'FIXTURE': str(tmp_path), 'CAMERA': camera},
        capture_output=True, text=True, timeout=10)
    payload = json.loads(proc.stdout)
    assert (payload['overall'] == 'RUNNING') == expected
    assert (proc.returncode == 0) == expected
