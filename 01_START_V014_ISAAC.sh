#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_prepare_runtime

if v014_gui_status >"$V014_RUNTIME/gui_status_before.txt" 2>&1; then
  cat "$V014_RUNTIME/gui_status_before.txt"
  gui_pid="$(v014_gui_pid || true)"
  [[ -n "$gui_pid" ]] || {
    v014_error "Port 8226 responded without an owned GUI PID"
    exit 1
  }
  v014_gui_has_motion_bvh "$gui_pid" || {
    v014_error "GUI PID $gui_pid lacks the required Motion BVH startup flags"
    exit 3
  }
  v014_log "Reusing dedicated V014 Isaac Sim GUI PID $gui_pid"
else
  if [[ -n "$(v014_gui_pid || true)" ]]; then
    v014_error "Port 8226 belongs to a GUI outside this V014 session"
    v014_error "Run the owning project's STOP_ALL script before starting V014"
    exit 3
  fi
  [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] || {
    v014_error "No graphical display is available"
    exit 2
  }
  launch_log="$V014_RUNS/gui_launch_$(date +%Y%m%d_%H%M%S)_$$.log"
  setsid "$ROOT/tools/launch_gui.sh" >"$launch_log" 2>&1 &
  launcher_pid=$!
  printf '%s\n' "$launcher_pid" >"$V014_RUNTIME/isaac_launcher.pid"

  # Cold Isaac startup on this host can take over 150 seconds before the
  # authenticated Python server begins listening.
  for _ in $(seq 1 300); do
    if v014_gui_status >"$V014_RUNTIME/gui_status_after.txt" 2>&1; then
      cat "$V014_RUNTIME/gui_status_after.txt"
      break
    fi
    kill -0 "$launcher_pid" 2>/dev/null || {
      v014_error "Isaac Sim launcher exited before the Python server was ready"
      tail -120 "$launch_log" >&2 || true
      exit 1
    }
    sleep 1
  done
  v014_gui_status >/dev/null 2>&1 || {
    v014_error "Isaac Sim GUI did not become ready within 300 seconds"
    exit 1
  }
  gui_pid="$(v014_gui_pid || true)"
  if [[ -z "$gui_pid" ]] || ! v014_gui_has_motion_bvh "$gui_pid"; then
    v014_error "GUI started without the required Motion BVH flags"
    exit 3
  fi
  printf '%s\n' "$gui_pid" >"$V014_RUNTIME/isaac.pid"
  v014_log "Isaac Sim GUI ready with PID $gui_pid"
fi

v014_log "Opening or safely reusing V014 Stage"
python3 tools/gui_link.py run-file \
  --file tools/open_v014_scene.py \
  --allow-remote-exec
