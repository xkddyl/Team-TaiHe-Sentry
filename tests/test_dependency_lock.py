import json
from pathlib import Path

from scripts.check_dependency_layers import parse_requirements


ROOT = Path(__file__).resolve().parents[1]


def test_python_lock_is_fully_pinned_and_declared_versions_match():
    requirements = parse_requirements(ROOT / "requirements.lock")
    assert requirements["numpy"] == "1.26.4"
    assert requirements["scipy"] == "1.11.4"
    assert "opencv-python-headless" not in requirements
    lock = json.loads(
        (ROOT / "manifests/V016_DEPENDENCY_LOCK.json").read_text()
    )
    assert lock["python_system_packages"]["opencv"]["version"] == "4.6.0"
    assert lock["ros"]["distribution"] == "jazzy"


def test_ros_packages_declare_python_dependencies():
    slam = (ROOT / "ros2_ws/src/sentry_slam/package.xml").read_text()
    fusion = (ROOT / "ros2_ws/src/sentry_fusion/package.xml").read_text()
    assert "python3-numpy" in slam and "python3-scipy" in slam
    assert "python3-numpy" in fusion and "python3-scipy" in fusion


def test_ci_installs_the_same_python_lock_used_by_validation():
    workflow = (
        ROOT / ".github/workflows/v0154-core-audit.yml"
    ).read_text(encoding="utf-8")
    assert "--requirement requirements.lock" in workflow
    assert "pip install pytest PyYAML numpy scipy" not in workflow


def test_dependency_manifest_records_all_layer_ownership():
    lock = json.loads(
        (ROOT / "manifests/V016_DEPENDENCY_LOCK.json").read_text()
    )
    assert lock["dependency_policy"]["python_transitive"] == (
        "CI environment only; validated with pip check"
    )
    assert lock["dependency_policy"]["system_packages"].startswith(
        "Ubuntu apt packages"
    )


def test_environment_check_accepts_standard_isaac_launcher(tmp_path):
    import os
    import subprocess

    launcher = tmp_path / 'isaac-sim.sh'
    launcher.write_text('#!/bin/sh\nexit 99\n')
    launcher.chmod(0o755)
    env = dict(os.environ, ISAAC_SIM_ROOT=str(tmp_path))
    env.pop('ISAAC_BIN', None)
    result = subprocess.run(['bash', str(ROOT / 'CHECK_ENVIRONMENT.sh'), '--pre-bootstrap'],
                            env=env, text=True, capture_output=True)
    assert f'PASS isaacsim: {launcher}' in result.stdout


def test_discovery_keeps_explicit_invalid_root_visible(tmp_path, monkeypatch):
    from scripts.capture_environment_snapshot import isaac_root

    monkeypatch.setenv('ISAAC_SIM_ROOT', str(tmp_path / 'missing'))
    assert isaac_root() == str(tmp_path / 'missing')


def test_discovery_finds_existing_toolchain_without_launching(tmp_path, monkeypatch):
    from scripts.capture_environment_snapshot import isaac_root, isaac_binary

    monkeypatch.delenv('ISAAC_SIM_ROOT', raising=False)
    monkeypatch.delenv('ISAAC_BIN', raising=False)
    monkeypatch.setattr(Path, 'home', classmethod(lambda cls: tmp_path))
    root = tmp_path / 'RoboMaster/toolchains/isaac601_lab_beta2p1'
    binary = root / 'env/bin/isaacsim'
    binary.parent.mkdir(parents=True)
    binary.write_text('#!/bin/sh\nexit 99\n')
    binary.chmod(0o755)
    assert isaac_root() == str(root)
    assert isaac_binary() == str(binary)


def test_discovery_honors_explicit_binary(tmp_path, monkeypatch):
    from scripts.capture_environment_snapshot import isaac_binary

    monkeypatch.setenv('ISAAC_BIN', str(tmp_path / 'operator-selected'))
    assert isaac_binary() == str(tmp_path / 'operator-selected')
