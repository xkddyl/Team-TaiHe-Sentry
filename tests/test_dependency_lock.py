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
