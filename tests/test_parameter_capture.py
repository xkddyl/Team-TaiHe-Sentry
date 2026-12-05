"""Exercise the production capture snippets with native/Python output separated."""
import os
from pathlib import Path
import subprocess

import pytest
import yaml
import json

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'scripts/capture_runtime_parameters.sh'


@pytest.mark.parametrize('return_code', [0, 7])
def test_dump_preserves_yaml_and_native_diagnostics_separately(tmp_path, return_code):
    package = tmp_path / 'ros2cli'
    package.mkdir()
    (package / '__init__.py').write_text('')
    (package / 'cli.py').write_text(
        'import os\ndef main(*, argv):\n'
        '    os.write(1, b"\\x1b[31mDDS diagnostic\\x1b[0m\\n")\n'
        '    os.write(2, b"native stderr\\n")\n'
        '    print("/sentry_slam:\\n  ros__parameters:\\n    value: 3")\n'
        f'    return {return_code}\n')
    source = SCRIPT.read_text()
    fragment = source[source.index('python3 - "$DUMP_PATH" >'):source.index('phase="PARAMETER_VALIDATION"')]
    dump = tmp_path / 'dump.yaml'
    result = subprocess.run(['bash', '-c', fragment], env={**os.environ,
        'RUN_DIR': str(tmp_path), 'DUMP_PATH': str(dump), 'PYTHONPATH': str(tmp_path)},
        capture_output=True, text=True)
    assert result.returncode == return_code
    assert yaml.safe_load(dump.read_text()) == {'/sentry_slam': {'ros__parameters': {'value': 3}}}
    assert (tmp_path / 'dump.stdout').read_bytes() == b'\x1b[31mDDS diagnostic\x1b[0m\n'
    assert (tmp_path / 'dump.stderr').read_text() == 'native stderr\n'


def test_capture_failure_writes_machine_readable_receipt(tmp_path):
    source = SCRIPT.read_text()
    fragment = source[source.index('phase="ENVIRONMENT_SETUP"'):source.index('set +u')]
    result = subprocess.run(['bash', '-e', '-c', fragment + '\nexit 7\n'], env={**os.environ,
        'RUN_DIR': str(tmp_path), 'SNAPSHOT_PATH': str(tmp_path / 'receipt.json')},
        capture_output=True, text=True)
    assert result.returncode == 7
    receipt = json.loads((tmp_path / 'receipt.json').read_text())
    assert receipt['status'] == 'FAIL'
    assert receipt['capture_exit_code'] == 7
    assert receipt['capture_phase'] == 'ENVIRONMENT_SETUP'


def test_corrupt_receipt_is_preserved_and_cleanup_runs(tmp_path):
    source = SCRIPT.read_text()
    fragment = source[source.index('phase="ENVIRONMENT_SETUP"'):source.index('set +u')]
    receipt = tmp_path / 'receipt.json'
    receipt.write_text('{truncated')
    result = subprocess.run(['bash', '-e', '-c', fragment +
        '\ncleanup() { touch "$RUN_DIR/cleanup.called"; }\nexit 0\n'],
        env={**os.environ, 'RUN_DIR': str(tmp_path), 'SNAPSHOT_PATH': str(receipt)},
        capture_output=True, text=True)
    assert result.returncode != 0
    assert (tmp_path / 'cleanup.called').exists()
    assert receipt.with_suffix('.json.invalid').read_text() == '{truncated'
    payload = json.loads(receipt.read_text())
    assert payload['status'] == 'FAIL'
    assert payload['reason'] == 'INVALID_CAPTURE_RECEIPT'


@pytest.mark.parametrize('original_exit,expected_exit', [(0, 9), (7, 7)])
def test_receipt_writer_failure_cannot_skip_cleanup(tmp_path, original_exit, expected_exit):
    source = SCRIPT.read_text()
    fragment = source[source.index('phase="ENVIRONMENT_SETUP"'):source.index('set +u')]
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    python = bindir / 'python3'
    python.write_text('#!/bin/sh\nexit 9\n')
    python.chmod(0o755)
    result = subprocess.run(['bash', '-e', '-c', fragment +
        '\ncleanup() { touch "$RUN_DIR/cleanup.called"; }\n' + f'exit {original_exit}\n'],
        env={**os.environ, 'PATH': str(bindir)+os.pathsep+os.environ['PATH'],
             'RUN_DIR': str(tmp_path), 'SNAPSHOT_PATH': str(tmp_path / 'receipt.json')},
        capture_output=True, text=True)
    assert (tmp_path / 'cleanup.called').exists()
    assert result.returncode == expected_exit
