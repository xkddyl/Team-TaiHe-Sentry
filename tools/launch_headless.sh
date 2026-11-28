#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$ROOT/.env" ]]; then
  set -a
  # shellcheck disable=SC1091
  source "$ROOT/.env"
  set +a
fi
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-}"
ISAAC_BIN="${ISAAC_BIN:-$ISAAC_SIM_ROOT/env/bin/isaacsim}"
ISAAC_ROS_LIB="${ISAAC_ROS_LIB:-$ISAAC_SIM_ROOT/env/lib/python3.12/site-packages/isaacsim/exts/isaacsim.ros2.core/jazzy/lib}"
LOG_ROOT="$ROOT/headless_runs"

[[ -x "$ISAAC_BIN" ]] || {
  echo "Missing Isaac Sim executable: ${ISAAC_BIN:-NOT_CONFIGURED}" >&2
  echo "Set ISAAC_SIM_ROOT or ISAAC_BIN." >&2
  exit 2
}
[[ -f /opt/ros/jazzy/setup.bash ]] || {
  echo "Missing ROS 2 Jazzy setup" >&2
  exit 2
}

if python3 - <<'PY'
import socket
s = socket.socket()
s.settimeout(0.7)
try:
    raise SystemExit(0 if s.connect_ex(("127.0.0.1", 8226)) == 0 else 1)
finally:
    s.close()
PY
then
  echo "127.0.0.1:8226 already in use; refusing to disturb another session" >&2
  exit 3
fi

set +u
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-57}"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:$ISAAC_ROS_LIB"
export PYTHONUNBUFFERED=1

mkdir -p "$LOG_ROOT"
run="$LOG_ROOT/$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$run"
printf '%s\n' "$run" > "$LOG_ROOT/LATEST"

cat > "$run/LAUNCH_INFO.txt" <<INFO
session_type=s_ros_fusion_v015_2_headless
isaac_bin=$ISAAC_BIN
candidate_root=$ROOT
remote_addr=127.0.0.1:8226
headless=true
window=false
ros_distro=$ROS_DISTRO
rmw_implementation=$RMW_IMPLEMENTATION
stage_autoload=no
robot_motion_autostart=no
INFO

exec "$ISAAC_BIN" isaacsim.exp.full \
  --no-window \
  --/app/window/hideUi=True \
  --enable isaacsim.code_editor.python_server \
  --enable isaacsim.ros2.bridge \
  --enable isaacsim.ros2.nodes \
  --/renderer/raytracingMotion/enabled=true \
  --/renderer/raytracingMotion/enableHydraEngineMasking=true \
  --/renderer/raytracingMotion/enabledForHydraEngines=0,1,2,3 \
  --/exts/isaacsim.code_editor.python_server/host=127.0.0.1 \
  --/exts/isaacsim.code_editor.python_server/port=8226 \
  --/exts/isaacsim.code_editor.python_server/require_auth=true \
  > "$run/kit_console.log" 2>&1
