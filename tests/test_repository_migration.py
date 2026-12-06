import ast
import hashlib
import json
import subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
MIGRATION=json.loads((ROOT/'manifests/FINAL_PATH_MIGRATION.json').read_text())


def test_historical_documents_are_byte_preserved_and_legacy_shell_roots_resolve():
    for row in MIGRATION['migrations']:
        path=ROOT/row['new']
        assert path.is_file() and not (ROOT/row['old']).exists()
        if row['kind']=='historical_document':
            assert hashlib.sha256(path.read_bytes()).hexdigest()==row['original_sha256']
        else:
            subprocess.run(['bash','-n',str(path)],check=True)
            line=next(s for s in path.read_text().splitlines() if s.startswith('ROOT='))
            # Evaluate just the ROOT assignment, never the executable body.
            line=line.replace('${BASH_SOURCE[0]}',str(path)).replace('$0',str(path))
            result=subprocess.check_output(['bash','-c',line+'\nprintf "%s" "$ROOT"'],text=True)
            assert Path(result)==ROOT


def test_current_python_and_shell_migration_consumers_parse():
    for name in MIGRATION['reference_updates']:
        p=ROOT/name
        if p.suffix=='.py':ast.parse(p.read_text())
        elif p.suffix=='.sh':subprocess.run(['bash','-n',str(p)],check=True)
