#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$ROOT/tools/v014_common.sh"
v014_source_ros_env
v014_source_workspace
ros2 service call /sentry/slam/load_map std_srvs/srv/Trigger "{}"

