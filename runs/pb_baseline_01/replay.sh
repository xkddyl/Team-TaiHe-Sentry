#!/bin/bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source runs/pb_baseline_01/install/setup.bash
export ROS_DOMAIN_ID=187 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
map_file="$(ros2 pkg prefix --share pb2025_nav_bringup)/map/simulation/rmul_2025.yaml"
/opt/ros/jazzy/lib/nav2_map_server/map_server --ros-args -r __node:=pb_static_map -p yaml_filename:="$map_file" > runs/pb_baseline_01/map_server.log 2>&1 &
launcher=$!
trap 'kill -TERM "$launcher" 2>/dev/null || true' EXIT
sleep 2
ros2 lifecycle set /pb_static_map configure
ros2 lifecycle set /pb_static_map activate
timeout 15 ros2 service call /pb_static_map/map nav_msgs/srv/GetMap "{}" | cut -c1-650
ros2 lifecycle set /pb_static_map deactivate
ros2 lifecycle set /pb_static_map cleanup
ros2 lifecycle set /pb_static_map shutdown
kill -TERM "$launcher" 2>/dev/null || true
wait "$launcher" || true
