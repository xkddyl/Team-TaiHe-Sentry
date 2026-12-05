import json,re
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
ASSETS=ROOT/'assets/external'
rows=[]
for layer in ASSETS.rglob('*'):
    if not layer.is_file() or layer.suffix not in ('.usd','.usda'):
        continue
    if layer.open('rb').read(8).startswith(b'PXR-USDC'):
        continue
    try:
        content=layer.read_text()
    except UnicodeDecodeError:
        continue
    for ref in re.findall(r'@([^@]+)@',content):
        p=Path(ref)
        resolved=(p if p.is_absolute() else layer.parent/p).resolve()
        rows.append({'layer':str(layer.relative_to(ASSETS)),'reference':ref,
                     'exists':resolved.exists(),'inside_asset_root':resolved.is_relative_to(ASSETS)})
problems=[r for r in rows if not r['exists'] or not r['inside_asset_root']]
result={'status':'BLOCKED' if problems else 'STATIC_VERIFIED', 'reference_count':len(rows),
        'problem_count':len(problems),'problems':problems,
        'scope':'Text reference paths only. Binary USD composition, textures, URDF equivalence and real calibration are NOT_TESTED. Original bytes remain unchanged; frozen manifest not rewritten.'}
Path(__file__).with_name('recovered_references.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
