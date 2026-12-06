import hashlib
import json
import subprocess
from tools.audit_evidence_inventory import inventory


def test_relative_root_duplicate_and_resume(tmp_path):
    subprocess.run(['git', 'init', '-q', str(tmp_path)], check=True)
    run = tmp_path / 'runs' / 'fixture'
    run.mkdir(parents=True)
    (run / 'sample').write_bytes(b'actual')
    entry = {'path': 'sample', 'size': 6, 'sha256': hashlib.sha256(b'actual').hexdigest()}
    manifest = run / 'ARTIFACT_MANIFEST.json'
    manifest.write_text(json.dumps({'root': 'runs/fixture', 'files': [entry, entry, {'path': 'missing'}]}))
    output = tmp_path / 'output'
    result = inventory(tmp_path, [manifest], output)
    assert result['registrations'] == 3
    assert result['unique_paths'] == 2
    assert result['status_counts'] == {'VERIFIED': 2, 'MISSING': 1}
    assert len(json.loads((output / 'hash_cache.json').read_text())) == 1
    assert inventory(tmp_path, [manifest], output) == result
    (run / 'sample').write_bytes(b'broken')
    assert inventory(tmp_path, [manifest], output)['status_counts']['MISMATCH_OR_INCOMPLETE_CONTRACT'] == 2
