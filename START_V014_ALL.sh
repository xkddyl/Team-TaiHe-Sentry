#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_prepare_runtime

play_after_start=0
start_rviz=1
for arg in "$@"; do
  case "$arg" in
    --play) play_after_start=1 ;;
    --no-rviz) start_rviz=0 ;;
    *)
      v014_error "Unknown option: $arg"
      exit 2
      ;;
  esac
done

stamp="$(date +%Y%m%d_%H%M%S)_$$"
run_dir="$V014_RUNS/all_$stamp"
mkdir -p "$run_dir"
ln -sfn "$run_dir" "$V014_RUNTIME/all_latest"

./01_START_V014_ISAAC.sh | tee "$run_dir/isaac_start.log"
v014_build_workspace_if_missing
v014_source_ros_env
v014_source_workspace

if ! ros2 node list --no-daemon --spin-time 5 2>/dev/null \
  | grep -qx '/v014_motion_runtime'; then
  setsid ./02_START_V014_ROS2.sh >"$run_dir/ros2.log" 2>&1 &
  printf '%s\n' "$!" >"$run_dir/ros2_wrapper.pid"
fi
for _ in $(seq 1 50); do
  if ros2 node list --no-daemon --spin-time 5 2>/dev/null \
    | grep -qx '/sentry_fusion'; then
    break
  fi
  sleep 1
done
if ! ros2 node list --no-daemon --spin-time 5 2>/dev/null \
  | grep -qx '/sentry_fusion'; then
  v014_error "V014 base ROS 2 stack failed to start"
  tail -120 "$run_dir/ros2.log" >&2 || true
  exit 1
fi

if [[ "$start_rviz" == "1" ]]; then
  v014_rviz_running=0
  for pid in $(pgrep -x rviz2 2>/dev/null || true); do
    if tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null \
      | grep -q 'S_ROS_FUSION_01_V014_2.rviz'; then
      v014_rviz_running=1
      break
    fi
  done
  if [[ "$v014_rviz_running" != "1" ]]; then
    setsid ./03_START_V014_RVIZ.sh >"$run_dir/rviz.log" 2>&1 &
    printf '%s\n' "$!" >"$run_dir/rviz_wrapper.pid"
  fi
  for _ in $(seq 1 20); do
    v014_rviz_running=0
    for pid in $(pgrep -x rviz2 2>/dev/null || true); do
      if tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null \
        | grep -q 'S_ROS_FUSION_01_V014_2.rviz'; then
        v014_rviz_running=1
        break
      fi
    done
    [[ "$v014_rviz_running" == "1" ]] && break
    sleep 1
  done
  [[ "$v014_rviz_running" == "1" ]] || {
    v014_error "V014 RViz2 failed to start"
    exit 1
  }
fi

if [[ "$play_after_start" == "1" ]]; then
  python3 tools/gui_link.py run-file \
    --file tools/play_v014_timeline.py \
    --allow-remote-exec >"$run_dir/timeline_play.log"
  sleep 5
fi

for _ in $(seq 1 90); do
  if ros2 node list --no-daemon --spin-time 5 2>/dev/null \
    | grep -qx '/v014_motion_runtime'; then
    break
  fi
  sleep 1
done
if [[ "$play_after_start" == "1" ]] \
  && ! ros2 node list --no-daemon --spin-time 5 2>/dev/null \
    | grep -qx '/v014_motion_runtime'; then
  v014_error "V014 Play epoch watcher did not start the motion runtime"
  exit 1
fi

status_ready=0
for attempt in $(seq 1 8); do
  status_file="$run_dir/status_attempt_${attempt}.txt"
  if ./CHECK_V014_STATUS.sh >"$status_file" 2>&1; then
    status_ready=1
    cp "$status_file" "$run_dir/status.txt"
    break
  fi
  cp "$status_file" "$run_dir/status.txt"
  sleep 3
done
cat "$run_dir/status.txt"
if [[ "$status_ready" != "1" ]]; then
  v014_error "V014 did not reach a healthy RUNNING/READY state"
  exit 1
fi
v014_log "V014 startup log directory: $run_dir"
