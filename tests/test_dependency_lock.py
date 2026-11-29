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
