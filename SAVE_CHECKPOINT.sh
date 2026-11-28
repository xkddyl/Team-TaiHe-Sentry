#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TASK_ID="${1:?usage: SAVE_CHECKPOINT.sh TASK_ID NEXT_ACTION [STATUS]}"
NEXT_ACTION="${2:?usage: SAVE_CHECKPOINT.sh TASK_ID NEXT_ACTION [STATUS]}"
STATUS="${3:-WIP}"
shift 3 || true
args=(
  --task-id "$TASK_ID"
  --next-action "$NEXT_ACTION"
  --status "$STATUS"
)
for step in "$@"; do
  args+=(--completed-step "$step")
done
python3 "$ROOT/tools/update_development_checkpoint.py" "${args[@]}"
echo "Checkpoint saved in $ROOT/project_memory/CHECKPOINT.json"
