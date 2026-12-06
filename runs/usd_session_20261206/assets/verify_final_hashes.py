import hashlib,json
from pathlib import Path
p=Path('runs/usd_session_20261206/assets/fusion_portable_tf_fixed/DERIVATION.json')
m=json.loads(p.read_text())
rows=[]
for f in m['files']:
 source=Path(f['source']); derived=p.parent/f['derived']
 digest=lambda path:hashlib.sha256(path.read_bytes()).hexdigest()
 rows.append({'source':str(source),'source_hash_unchanged':digest(source)==f['source_sha256'],'derived':str(derived),'derived_hash_unchanged':digest(derived)==f['derived_sha256']})
r={'status':'PASS' if all(x['source_hash_unchanged'] and x['derived_hash_unchanged'] for x in rows) else 'FAIL','files':rows}
print(json.dumps(r,indent=2));raise SystemExit(0 if r['status']=='PASS' else 1)
