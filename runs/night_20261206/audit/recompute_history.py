"""Read-only independent arithmetic check of preserved historical inputs."""
from pathlib import Path
import csv, hashlib, json, datetime, subprocess
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
OLD=Path('/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3')
inputs=[]
def read(path):
 inputs.append({'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'size_bytes':path.stat().st_size})
 return path
rows=list(csv.DictReader(read(OLD/'runs/pose_graph_truth_eval/POSE_BEFORE_AFTER.csv').open()))
truth=np.array([[float(r['truth_x']),float(r['truth_y'])] for r in rows])
ate={}
for prefix in ['pre','post']:
 estimate=np.array([[float(r[prefix+'_x']),float(r[prefix+'_y'])] for r in rows]); a=estimate-estimate.mean(0); b=truth-truth.mean(0)
 u,_,vt=np.linalg.svd(a.T@b); correction=np.eye(2); correction[-1,-1]=np.linalg.det(u@vt); rotation=u@correction@vt
 errors=np.linalg.norm(a@rotation-b,axis=1)
 ate[prefix]={'samples':len(rows),'ate_rmse_m':float(np.sqrt(np.mean(errors**2))),'target_0p1m_met':bool(np.sqrt(np.mean(errors**2))<=.1)}
original=json.loads(read(ROOT/'runs/pose_graph/RESULT.json').read_text())
profile=list(csv.DictReader(read(ROOT/'runs/slam_realtime/live_profile_focused1.csv').open()))
values=np.array([float(r['total_ms']) for r in profile]); p95=float(np.percentile(values,95))
keyframes=json.loads(read(OLD/'maps/rmul2027_3v3_v015_3/keyframes/keyframes.json').read_text())
r={'source_sha':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),'time':datetime.datetime.now().astimezone().isoformat(),'scope':'Independent SE(2) SVD alignment of preserved derived keyframe truth CSV; no new collection, estimator run or sensor-time proof. Profiling arithmetic only.','inputs':inputs,'ate':ate,'matches_preserved_ate_within_1e_9':abs(ate['pre']['ate_rmse_m']-original['before']['ate_rmse_m'])<1e-9 and abs(ate['post']['ate_rmse_m']-original['after']['ate_rmse_m'])<1e-9,'profile':{'rows':len(profile),'total_p95_ms':p95,'matches_preserved_p95_within_1e_9':abs(p95-json.loads((ROOT/'runs/slam_realtime/RESULT.json').read_text())['stage_ms']['total']['p95'])<1e-9},'historical_origins':{'keyframes':len(keyframes),'missing_sensor_origin_base':sum(r.get('sensor_origin_base') is None for r in keyframes)},'limits':['CSV truth associations are inherited, not independently re-established from sensor bags.','Frozen ATE remains FAIL; no new algorithm quality claim.','All historical keyframes lack measurement-time sensor origins; exact occupancy rebuild BLOCKED.','88.45% full-route timestamp matching and 22.17% regional coverage not recomputed here.']}
print(json.dumps(r,ensure_ascii=False,indent=2))
