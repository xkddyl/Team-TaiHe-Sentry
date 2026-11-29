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
by_id={}
for group in ('tasks','validation_tasks','remediation_tasks','v016_tasks'):
    by_id.update({t['id']:t for t in q.get(group,[])})
for task_id in q['priority_order'][:5]:
 t=by_id.get(task_id,{'status':'UNKNOWN','title':'MISSING_TASK_DEFINITION'})
 print(task_id,t['status'],t['title'])
PY
echo "=== Next action"
sed -n '1,220p' project_memory/NEXT_ACTION.md
echo "=== Project state"
"$ROOT/CHECK_PROJECT_STATE.sh"
