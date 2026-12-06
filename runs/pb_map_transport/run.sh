#!/bin/bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source runs/pb_baseline_01/install/setup.bash
export ROS_DOMAIN_ID=188 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
map_file="$(ros2 pkg prefix --share pb2025_nav_bringup)/map/simulation/rmul_2025.yaml"
d=runs/pb_map_transport
/opt/ros/jazzy/lib/nav2_map_server/map_server --ros-args -r __node:=pb_static_map -p yaml_filename:="$map_file" &
pid=$!
trap 'kill -TERM "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
sleep 2
ros2 lifecycle set /pb_static_map configure
ros2 lifecycle set /pb_static_map activate
ros2 lifecycle get /pb_static_map
ros2 topic info /map --verbose
/usr/bin/python3 "$d/check.py"
timeout 8 ros2 topic echo /map --once --field info --qos-durability transient_local || echo "cli_exit=$?"
timeout 10 ros2 topic echo /map --once --field info --qos-durability transient_local --qos-reliability reliable
