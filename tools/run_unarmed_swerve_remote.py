"""Run via gui_link.py run-file; uses the existing authenticated Isaac session.

Creates a unique local evidence directory, runs the frozen three-repeat protocol,
and restores the existing file-backed stage. Offline analysis decides acceptance.
"""
from datetime import datetime, timezone
from pathlib import Path
import hashlib
import json

root = Path(__file__).resolve().parents[1]
source_path = root / 'tools/unarmed_swerve_experiment.py'
source = source_path.read_text()
# Kit may retain an old imported module: execute the exact verified source text.
scope = {'__name__': 'unarmed_fixture_verified_source', '__file__': str(source_path)}
exec(compile(source, str(source_path), 'exec'), scope)
output = root / 'runs/unarmed_swerve' / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
print(json.dumps({'output': str(output), 'source_sha256': hashlib.sha256(source.encode()).hexdigest()}))
result = await scope['run'](output)
if result.get('execution') != 'COMPLETED' or result.get('errors'):
    raise RuntimeError('Experiment execution failed; inspect its saved evidence')
