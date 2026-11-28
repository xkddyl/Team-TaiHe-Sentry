#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
fail=0
for command in python3 ros2 colcon; do
  command -v "$command" >/dev/null || { echo "MISSING $command"; fail=1; }
done
[[ -x /home/xkddyl/RoboMaster/toolchains/isaac601_lab_beta2p1/env/bin/isaacsim ]] \
  && echo "PASS isaacsim" || { echo "MISSING isaacsim"; fail=1; }
[[ -f /opt/ros/jazzy/setup.bash ]] \
  && echo "PASS ROS 2 Jazzy" || { echo "MISSING ROS 2 Jazzy"; fail=1; }
[[ -f "$ROOT/ros2_ws/install/setup.bash" ]] \
  && echo "PASS ROS workspace build" || { echo "MISSING ROS workspace build"; fail=1; }
python3 -m json.tool "$ROOT/config/S_ROS_FUSION_01_V014_2.json" >/dev/null \
  && echo "PASS runtime configuration"
exit "$fail"
