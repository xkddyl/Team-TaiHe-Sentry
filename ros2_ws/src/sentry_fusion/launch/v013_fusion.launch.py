from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    root = str(Path(__file__).resolve().parents[4])
    common_parameters = [{"use_sim_time": True}]
    enable_fusion = LaunchConfiguration("enable_fusion")
    enable_slam = LaunchConfiguration("enable_slam")
    enable_sync = LaunchConfiguration("enable_sync")
    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_fusion", default_value="true"),
            DeclareLaunchArgument("enable_slam", default_value="true"),
            DeclareLaunchArgument("enable_sync", default_value="true"),
            Node(
                package="sentry_fusion",
                executable="fusion_node",
                name="sentry_fusion",
                output="screen",
                parameters=[
                    common_parameters[0],
                    {
                        "reference_frame": "odom",
                        "calibration_mode": "opencalib_sim",
                        "projection_scale": 0.5,
                        "minimum_range_m": 0.35,
                        "strict_temporal_mode": True,
                        "max_tf_lookup_lag_s": 0.0,
                    },
                ],
                condition=IfCondition(enable_fusion),
            ),
            Node(
                package="sentry_fusion",
                executable="sync_monitor",
                name="sentry_sensor_sync_monitor",
                output="screen",
                parameters=common_parameters,
                condition=IfCondition(enable_sync),
            ),
            Node(
                package="sentry_fusion",
                executable="tf_timestamp_bridge",
                name="sentry_tf_timestamp_bridge",
                output="screen",
                parameters=common_parameters,
            ),
            Node(
                package="sentry_slam",
                executable="preprocess",
                name="sentry_slam_preprocess",
                output="screen",
                parameters=[
                    common_parameters[0],
                    root
                    + "/ros2_ws/src/sentry_slam/config/slam.yaml",
                ],
                condition=IfCondition(enable_slam),
            ),
            Node(
                package="sentry_slam",
                executable="slam",
                name="sentry_slam",
                output="screen",
                parameters=[
                    common_parameters[0],
                    root
                    + "/ros2_ws/src/sentry_slam/config/slam.yaml",
                ],
                condition=IfCondition(enable_slam),
            ),
        ]
    )
