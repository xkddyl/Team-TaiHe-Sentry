"""Recompute time-grid and integration facts without causal attribution."""
import json
import hashlib
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
output=ROOT/"runs/dynamics_04/history_review.json"
paths=[ROOT/"runs/physx_path_20261206/physical_01/samples.jsonl"]
paths += sorted((ROOT/"runs/continuous_trajectory_20261206").glob("*/samples.jsonl"))
results=[]
for path in paths:
    rows=[json.loads(line) for line in path.read_text().splitlines()]
    for trial in sorted({r["trial"] for r in rows}):
        selected=[r for r in rows if r["trial"]==trial]
        t=np.array([r["sim_s"] for r in selected])
        p=np.array([r["position"][:2] for r in selected])
        v=np.array([r["world_linear"][:2] for r in selected])
        dt=np.diff(t)
        if not np.isfinite(np.concatenate((t,p.ravel(),v.ravel()))).all() or np.any(dt<=0):
            raise ValueError("invalid historical measurement")
        displacement=p[-1]-p[0]
        item={"path":str(path.relative_to(ROOT)),"sha256":hashlib.sha256(path.read_bytes()).hexdigest(),"trial":trial,"count":len(t),"dt_min":float(dt.min()),"dt_max":float(dt.max()),"gaps_over_25ms":int(sum(dt>.025))}
        item["endpoint_integration_residual_m"]={name:float(np.linalg.norm((dt[:,None]*values).sum(0)-displacement)) for name,values in [("left",v[:-1]),("right",v[1:]),("trapezoid",(v[:-1]+v[1:])/2)]}
        item["missing_for_causal_claim"]=["paired COM and tracked-origin velocities","per-physics-substep sample phase","relative tangential contact velocity"]
        results.append(item)
output.write_text(json.dumps(results,indent=2))
print("historical series",len(results))
