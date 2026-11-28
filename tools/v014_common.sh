#!/usr/bin/env bash

V014_ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
V013_ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01"
V014_ROS_SETUP="/opt/ros/jazzy/setup.bash"
V014_WS_SETUP="$V014_ROOT/ros2_ws/install/setup.bash"
V014_RUNTIME="$V014_ROOT/runtime"
V014_RUNS="$V014_ROOT/runs"
export V014_ROOT V013_ROOT V014_ROS_SETUP V014_WS_SETUP V014_RUNTIME V014_RUNS

v014_log() {
  printf '[V014] %s\n' "$*"
}

v014_error() {
  printf '[V014][ERROR] %s\n' "$*" >&2
}

v014_source_ros_env() {
  if [[ "${SENTRY_V014_ROS_ENV_READY:-0}" == "1" ]] \
    && command -v ros2 >/dev/null 2>&1; then
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-57}"
    export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
    return 0
  fi
  [[ -f "$V014_ROS_SETUP" ]] || {
    v014_error "Missing ROS 2 Jazzy setup: $V014_ROS_SETUP"
    return 1
  }
  local trace_was_set=0
  local trace_value=""
  if [[ -v COLCON_TRACE ]]; then
    trace_was_set=1
    trace_value="$COLCON_TRACE"
  fi
  set +u
  source "$V014_ROS_SETUP"
  export ROS_DISTRO=jazzy
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-57}"
  if [[ "$trace_was_set" == "1" ]]; then
    export COLCON_TRACE="$trace_value"
  else
    unset COLCON_TRACE
  fi
  set -u
  export SENTRY_V014_ROS_ENV_READY=1
}

v014_source_workspace() {
  [[ -f "$V014_WS_SETUP" ]] || {
    v014_error "Missing workspace setup: $V014_WS_SETUP"
    return 1
  }
  local trace_was_set=0
  local trace_value=""
  if [[ -v COLCON_TRACE ]]; then
    trace_was_set=1
    trace_value="$COLCON_TRACE"
  fi
  set +u
  source "$V014_WS_SETUP"
  if [[ "$trace_was_set" == "1" ]]; then
    export COLCON_TRACE="$trace_value"
  else
    unset COLCON_TRACE
  fi
  set -u
}

v014_build_workspace_if_missing() {
  [[ -f "$V014_WS_SETUP" ]] && return 0
  mkdir -p "$V014_ROOT/runs"
  local build_log
  build_log="$V014_ROOT/runs/ros2_build_$(date +%Y%m%d_%H%M%S)_$$.log"
  v014_log "Building isolated V014.1 sentry_fusion workspace"
  (
    cd "$V014_ROOT/ros2_ws"
    set +u
    source "$V014_ROS_SETUP"
    set -u
    colcon --log-base log_v014_2 build \
      --base-paths src \
      --build-base build_v014_2 \
      --install-base install \
      --event-handlers console_direct+
  ) >"$build_log" 2>&1 || {
    v014_error "ROS 2 workspace build failed; see $build_log"
    tail -100 "$build_log" >&2
    return 1
  }
}

v014_prepare_runtime() {
  mkdir -p "$V014_RUNTIME" "$V014_RUNS"
  chmod 700 "$V014_RUNTIME"
}

v014_gui_status() {
  python3 "$V014_ROOT/tools/gui_link.py" status
}

v014_gui_pid() {
  local pid
  pid="$(
    ss -H -ltnp 2>/dev/null \
      | awk '/127\.0\.0\.1:8226/ { if (match($0, /pid=[0-9]+/)) print substr($0, RSTART+4, RLENGTH-4) }' \
      | head -1
  )"
  [[ -n "$pid" ]] && printf '%s\n' "$pid"
}

v014_gui_has_motion_bvh() {
  local pid="$1"
  [[ -r "/proc/$pid/cmdline" ]] || return 1
  tr '\0' '\n' < "/proc/$pid/cmdline" \
    | grep -qx -- '--/renderer/raytracingMotion/enabled=true'
}

v014_pid_alive() {
  local file="$1"
  [[ -f "$file" ]] || return 1
  local pid
  pid="$(tr -dc '0-9' < "$file")"
  [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null
}
