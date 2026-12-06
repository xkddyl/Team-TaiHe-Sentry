#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
fail=0

echo "repository=$(git remote get-url origin 2>/dev/null || echo UNSET)"
echo "branch=$(git rev-parse --abbrev-ref HEAD 2>/dev/null || echo UNKNOWN)"
echo "commit=$(git rev-parse HEAD 2>/dev/null || echo UNKNOWN)"
git status --short --branch

for file in \
  project_memory/PROJECT_CONTEXT.md \
  project_memory/CURRENT_STATE.json \
  project_memory/DEVELOPMENT_HISTORY.md \
  project_memory/DECISION_LOG.md \
  project_memory/KNOWN_ISSUES.md \
  project_memory/TASK_QUEUE.json \
  project_memory/NEXT_ACTION.md \
  project_memory/CHECKPOINT.json \
  project_memory/ACCEPTANCE_CRITERIA.json \
  project_memory/RECOVERY_GUIDE.md \
  maps/rmul2027_3v3_v015_3/keyframes/keyframes.json \
  maps/rmul2027_3v3_v015_3/pose_graph.json; do
  if [[ -f "$file" ]]; then
    echo "PASS $file"
  else
    echo "MISSING $file"
    fail=1
  fi
done

if ! python3 - <<'PY'
import json
from pathlib import Path
state=json.loads(Path('project_memory/CURRENT_STATE.json').read_text())
checkpoint=json.loads(Path('project_memory/CHECKPOINT.json').read_text())
queue=json.loads(Path('project_memory/TASK_QUEUE.json').read_text())
if not state.get('status') or not state.get('phase') or not (state['phase']==checkpoint.get('phase')==queue.get('phase')):
    raise SystemExit('FAIL inconsistent or empty current project state')
print(f"project_state={state.get('status')}")
print(f"checkpoint_task={checkpoint.get('phase')}")
print(f"next_task={queue.get('phase')}")
map_dir=Path('maps/rmul2027_3v3_v015_3')
if map_dir.is_dir():
    print('formal_map_keyframes=' + str(len(json.loads((map_dir/'keyframes/keyframes.json').read_text()))))
    graph=json.loads((map_dir/'pose_graph.json').read_text())
    print('formal_map_edges=' + str(len(graph.get('edges',[]))))
PY
then
  fail=1
fi

if command -v python3 >/dev/null \
  && python3 -c 'import numpy, scipy, yaml, cv2' >/dev/null 2>&1; then
  echo "PASS Python runtime imports"
else
  echo "MISSING Python runtime imports"
  fail=1
fi

exit "$fail"
