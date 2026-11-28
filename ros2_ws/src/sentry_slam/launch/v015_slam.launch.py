from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    root = str(Path(__file__).resolve().parents[4])
    parameters = [{"use_sim_time": True}]
    return LaunchDescription(
        [
            Node(
                package="sentry_slam",
                executable="preprocess",
                name="sentry_slam_preprocess",
                output="screen",
                parameters=parameters,
            ),
            Node(
                package="sentry_slam",
                executable="slam",
                name="sentry_slam",
                output="screen",
                parameters=[
                    parameters[0],
                    root + "/ros2_ws/src/sentry_slam/config/slam.yaml",
                ],
            ),
        ]
    )

