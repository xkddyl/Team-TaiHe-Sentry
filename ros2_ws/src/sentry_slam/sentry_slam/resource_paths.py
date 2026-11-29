"""Installed ROS package resource locations."""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def slam_config_file() -> Path:
    return Path(get_package_share_directory("sentry_slam")) / "config/slam.yaml"
