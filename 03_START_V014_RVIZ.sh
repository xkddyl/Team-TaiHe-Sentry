#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_prepare_runtime
v014_source_ros_env
v014_source_workspace

find_v014_rviz() {
  local pid
  for pid in $(pgrep -x rviz2 2>/dev/null || true); do
    [[ "$(readlink -f "/proc/$pid/cwd" 2>/dev/null)" == "$ROOT" ]] \
      || continue
    tr '\0' '\n' < "/proc/$pid/cmdline" 2>/dev/null \
      | grep -q -- 'S_ROS_FUSION_01_V014_2.rviz' \
      && {
        printf '%s\n' "$pid"
        return 0
      }
  done
  return 1
}

pid="$(find_v014_rviz || true)"
if [[ -n "$pid" ]]; then
  v014_log "V014 RViz2 already RUNNING with PID $pid"
  command -v wmctrl >/dev/null 2>&1 && wmctrl -a RVIZ 2>/dev/null || true
  exit 0
fi

setsid rviz2 -d "$ROOT/config/S_ROS_FUSION_01_V014_2.rviz" \
  --ros-args -p use_sim_time:=true &
rviz_pid=$!
printf '%s\n' "$rviz_pid" >"$V014_RUNTIME/rviz.pid"

cleanup() {
  local rc=$?
  trap - EXIT INT TERM
  python3 "$ROOT/tools/v014_runtime.py" stop-rviz \
    >"$V014_RUNTIME/rviz_stop_on_exit.json" 2>&1 || true
  kill -TERM "$rviz_pid" 2>/dev/null || true
  sleep 1
  kill -KILL "$rviz_pid" 2>/dev/null || true
  wait "$rviz_pid" 2>/dev/null || true
  rm -f "$V014_RUNTIME/rviz.pid"
  [[ "$rc" == "0" ]] && exit 0
  exit 130
}
trap cleanup EXIT INT TERM

for _ in $(seq 1 30); do
  if ros2 node list --no-daemon --spin-time 5 2>/dev/null \
    | grep -Eq '^/(rviz|rviz2)$'; then
    break
  fi
  kill -0 "$rviz_pid" 2>/dev/null || {
    v014_error "RViz2 exited before becoming ready"
    exit 1
  }
  sleep 1
done
v014_log "RViz2 READY with PID $rviz_pid and use_sim_time=true"
set +e
wait "$rviz_pid"
rc=$?
set -e
exit "$rc"
