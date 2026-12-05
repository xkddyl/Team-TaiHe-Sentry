import subprocess,json,sys,datetime,pathlib
root=pathlib.Path(__file__).resolve().parents[2]
name,cmd=sys.argv[1:]
out=root/'runs/night_20261206'/name
out.parent.mkdir(parents=True,exist_ok=True)
if any(out.with_suffix(suffix).exists() for suffix in ('.stdout','.stderr','.json')):
 raise SystemExit('Refusing to overwrite an existing receipt')
start=datetime.datetime.now(datetime.timezone.utc).isoformat()
with out.with_suffix('.stdout').open('w') as so,out.with_suffix('.stderr').open('w') as se:
 p=subprocess.run(['bash','-c',cmd],cwd=root,stdout=so,stderr=se)
r={'command':cmd,'cwd':str(root),'source_sha':subprocess.check_output(['git','rev-parse','HEAD'],cwd=root,text=True).strip(),'started_at':start,'exit_code':p.returncode}
out.with_suffix('.json').write_text(json.dumps(r,indent=2)+'\n')
print(json.dumps(r))
print(out.with_suffix('.stdout').read_text()[-5000:]); print(out.with_suffix('.stderr').read_text()[-2000:])
