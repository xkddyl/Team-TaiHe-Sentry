#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
python3 - <<'PY'
import json,subprocess
from pathlib import Path
print("Git",subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
paths=['manifests/V016_INDEPENDENT_REMEDIATION.json','manifests/PB_FINAL_ACCEPTANCE_MATRIX.json','runs/audit_remediation_20261206/evidence_registration.json','reports/CHASSIS_CONTINUOUS_20261206_REPORT.md','runs/pb_checkpoint_20261206/action_results.log','runs/physx_path_20261206/physical_01/analysis/physical_tracking.png','scenes/Sentry_V015_3_RMUL2027_3V3.usda']
for name in paths:
 p=Path(name);print('AVAILABLE' if p.is_file() else 'MISSING',p.resolve())
matrix=Path(paths[0])
if matrix.is_file():
 for row in json.loads(matrix.read_text())['defects']:print(row['id'],row['status'],'closed=',row['closed'])
PY
