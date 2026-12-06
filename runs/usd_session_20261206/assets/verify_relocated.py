import hashlib,json,sys
from pathlib import Path
from pxr import Sdf,Usd,UsdUtils
root=Path(sys.argv[1]).resolve()
manifest=json.loads((root/'DERIVATION.json').read_text())
entry=root/manifest['derived_entry']
layers,assets,missing=UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(entry)))
assert not missing,missing
assert all(Path(p).resolve().is_relative_to(root) for p in [l.realPath for l in layers]+list(assets))
for row in manifest['files']:
 assert hashlib.file_digest((root/row['derived']).open('rb'),'sha256').hexdigest()==row['derived_sha256']
stage=Usd.Stage.Open(str(entry))
assert stage and not stage.GetCompositionErrors()
assert len(list(stage.TraverseAll()))==manifest['prim_count']
print(json.dumps({'status':'STATIC_VERIFIED','entry':str(entry),'layers':len(layers),
 'assets':len(assets),'unresolved':missing,'prims':len(list(stage.TraverseAll())),
 'source_entry_not_loaded':manifest['source_entry'] not in [l.realPath for l in layers],
 'usd_version':list(Usd.GetVersion()),'pid':__import__('os').getpid()},indent=2))
