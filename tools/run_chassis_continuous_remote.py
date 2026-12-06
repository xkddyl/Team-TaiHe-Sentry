"""Chassis Physics Experiment via existing authenticated GUI; no new instance."""
from pathlib import Path
from datetime import datetime, timezone
import json,hashlib
root=Path(__file__).resolve().parents[1];path=root/'tools/physx_path_experiment.py';source=path.read_text()
scope={'__name__':'chassis_continuous_remote','__file__':str(path)}
exec(compile(source,str(path),'exec'),scope)
output=root/'runs/continuous_trajectory_20261206'/datetime.now(timezone.utc).strftime('physical_%Y%m%dT%H%M%S%fZ')
print(json.dumps({'output':str(output),'source_sha256':hashlib.sha256(source.encode()).hexdigest()}))
result=await scope['run'](output,root/'config/chassis_continuous_trajectory.json')
if result.get('execution')!='COMPLETED' or result.get('errors'):raise RuntimeError('Chassis Physics Experiment failed; retained receipts')
