"""Use gui_link.py run-file; a unique evidence directory is created per invocation."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
root=Path(__file__).resolve().parents[1];path=root/'tools/physx_path_experiment.py';source=path.read_text()
scope={'__name__':'physical_path_verified_source','__file__':str(path)}
exec(compile(source,str(path),'exec'),scope)
output=root/'runs/physx_path'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
print(json.dumps({'output':str(output),'source_sha256':hashlib.sha256(source.encode()).hexdigest()}))
result=await scope['run'](output)
if result.get('execution')!='COMPLETED' or result.get('errors'):raise RuntimeError('Physical execution failed; inspect saved receipt')
