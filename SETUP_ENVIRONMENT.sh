#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
INSTALL=0
[[ "${1:-}" == "--install-system" ]] && INSTALL=1
if [[ -f "$ROOT/.env" ]]; then
  set -a
  source "$ROOT/.env"
  set +a
fi
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-57}"
if [[ "$INSTALL" == "1" ]]; then
  sudo apt-get update
  sudo apt-get install -y \
    python3-numpy python3-scipy python3-opencv python3-yaml \
    python3-matplotlib python3-psutil python3-pytest \
    build-essential cmake git git-lfs gh rsync zstd ffmpeg
  if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
  fi
  rosdep update
  rosdep install \
    --from-paths "$ROOT/ros2_ws/src" \
    --ignore-src \
    --rosdistro jazzy \
    -y
fi
cd "$ROOT/ros2_ws"
colcon build --symlink-install
cd "$ROOT"
echo "V016 development environment ready at $ROOT"
"$ROOT/CHECK_ENVIRONMENT.sh"
