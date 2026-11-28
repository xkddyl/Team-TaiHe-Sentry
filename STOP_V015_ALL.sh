#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_prepare_runtime

stop_isaac=0
stop_rviz=0
for arg in "$@"; do
  case "$arg" in
    --all) stop_isaac=1; stop_rviz=1 ;;
    --isaac) stop_isaac=1 ;;
    --rviz) stop_rviz=1 ;;
    *) exit 2 ;;
  esac
done

v014_source_ros_env
v014_source_workspace

python3 tools/gui_link.py run-file --file tools/stop_v014_timeline.py --allow-remote-exec --timeout 120 >/dev/null 2>&1 || true
touch "$V014_RUNTIME/motion_stop.request"
python3 tools/v014_runtime.py stop-ros >"$V014_RUNTIME/stop_ros.json" 2>&1 || true
python3 - "$V014_RUNTIME/motion_stop.request" <<'PY'
from pathlib import Path
import sys
Path(sys.argv[1]).unlink(missing_ok=True)
PY
if [[ "$stop_rviz" == "1" ]]; then
  python3 tools/v014_runtime.py stop-rviz >"$V014_RUNTIME/stop_rviz.json" 2>&1 || true
fi
if [[ "$stop_isaac" == "1" ]]; then
  gui_pid="$(v014_gui_pid || true)"
  if [[ -n "$gui_pid" ]]; then
    command_line="$(tr '\0' ' ' < "/proc/$gui_pid/cmdline" 2>/dev/null || true)"
    if [[ "$command_line" == *"isaacsim.exp.full"* ]] \
      && [[ "$command_line" == *"port=8226"* ]]; then
      kill -INT "$gui_pid" 2>/dev/null || true
    fi
  fi
fi
printf '[V015] stopped; Isaac=%s RViz=%s\n' "$stop_isaac" "$stop_rviz"

