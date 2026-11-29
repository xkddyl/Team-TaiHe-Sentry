from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def test_installed_slam_config_is_resolved_from_package_share():
    from sentry_slam.resource_paths import slam_config_file

    expected = (
        Path(get_package_share_directory("sentry_slam"))
        / "config"
        / "slam.yaml"
    )
    assert slam_config_file() == expected
    assert slam_config_file().is_file()


def test_launch_files_do_not_infer_project_root_with_parents_index():
    for relative in (
        "ros2_ws/src/sentry_slam/launch/v015_slam.launch.py",
        "ros2_ws/src/sentry_fusion/launch/v013_fusion.launch.py",
    ):
        text = (Path(__file__).resolve().parents[1] / relative).read_text(
            encoding="utf-8"
        )
        assert "parents[4]" not in text
