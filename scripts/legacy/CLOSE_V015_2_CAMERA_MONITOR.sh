#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$ROOT/tools/v015_3_common.sh"
if v0152_pid_alive "$V0152_RUNTIME/camera_monitor.pid"; then
  pid="$(tr -dc '0-9' < "$V0152_RUNTIME/camera_monitor.pid")"
  if v0152_pid_owned_by_project "$pid"; then
    kill -TERM "$pid" 2>/dev/null || true
  fi
fi
rm -f "$V0152_RUNTIME/camera_monitor.pid"
echo "V015.3 camera monitor closed; fusion backend remains running"
