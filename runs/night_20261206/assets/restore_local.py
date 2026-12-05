"""Copy authorized local assets without altering original bytes or frozen sources."""
import hashlib
import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
OLD = Path('/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3')
DEST = ROOT / 'assets/external'
manifest = json.loads((ROOT / 'manifests/V016_ASSET_MANIFEST.json').read_text())
files = {}
for row in manifest['files']:
    source = OLD / 'assets/external' / row['path']
    assert hashlib.file_digest(source.open('rb'), 'sha256').hexdigest() == row['sha256']
    files[row['path']] = source.resolve()
# Copy the entire original USD payload and field tree, not just the manifest roots.
for prefix in ['robot/Sentry_fixed_2/payloads', 'field/raw/simulators/rmul2027-3v3',
               'opencalib/assets/joint_four_hole', 'opencalib/assets/factory_five_hole']:
    source = (OLD / 'assets/external' / prefix).resolve()
    for path in source.rglob('*'):
        if path.is_file():
            files[str(Path(prefix) / path.relative_to(source))] = path
rows = []
for relative, source in files.items():
    target = DEST / relative
    if target.exists():
        raise RuntimeError(f'refusing overwrite: {target}')
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)
    digest = hashlib.file_digest(source.open('rb'), 'sha256').hexdigest()
    assert hashlib.file_digest(target.open('rb'), 'sha256').hexdigest() == digest
    rows.append({'source': str(source), 'target': str(target.relative_to(ROOT)),
                 'sha256': digest, 'size_bytes': target.stat().st_size})
Path(__file__).with_name('local_copy_receipt.json').write_text(json.dumps({
    'status': 'PARTIAL_LOCAL_RECOVERY', 'files': rows,
    'scope': 'Exact local copies. No remote commit authenticity or transitive scene completeness claimed.',
    'total_bytes': sum(r['size_bytes'] for r in rows)}, indent=2) + '\n')
print(f'Copied {len(rows)} files, {sum(r["size_bytes"] for r in rows)} bytes')
