#!/bin/bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=189 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
d=runs/pb_checkpoint_20261206
pids=()
trap 'for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done; wait || true' EXIT
/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher --frame-id map --child-frame-id base_link > "$d/tf.log" 2>&1 &
pids+=($!)
for spec in nav2_planner/planner_server nav2_smoother/smoother_server; do
 /opt/ros/jazzy/lib/$spec --ros-args --params-file "$d/servers.yaml" > "$d/${spec##*/}.log" 2>&1 &
 pids+=($!)
done
python3 "$d/actions.py"
