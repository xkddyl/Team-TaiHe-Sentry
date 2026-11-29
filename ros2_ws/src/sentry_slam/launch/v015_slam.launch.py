from launch import LaunchDescription
from launch_ros.actions import Node
from sentry_slam.resource_paths import slam_config_file


def generate_launch_description():
    slam_config = str(slam_config_file())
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
                    slam_config,
                ],
            ),
        ]
    )

