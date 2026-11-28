#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
echo "=== Last checkpoint"
python3 -m json.tool project_memory/CHECKPOINT.json
echo "=== Highest-priority tasks"
python3 - <<'PY'
import json
q=json.load(open('project_memory/TASK_QUEUE.json'))
by_id={t['id']:t for t in q['tasks']}
for task_id in q['priority_order'][:5]:
 t=by_id[task_id]
 print(task_id,t['status'],t['title'])
PY
echo "=== Next action"
sed -n '1,220p' project_memory/NEXT_ACTION.md
echo "=== Project state"
"$ROOT/CHECK_PROJECT_STATE.sh"
