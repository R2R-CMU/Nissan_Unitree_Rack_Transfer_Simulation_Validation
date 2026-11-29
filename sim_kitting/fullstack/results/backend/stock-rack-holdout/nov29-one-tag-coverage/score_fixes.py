"""Compare optical estimates to the physical pelvis only in this post-run evaluator."""
import hashlib
import json
from pathlib import Path
import numpy as np
from run import cfg,study,folder
def distance_yaw(a,b):
    return float(abs(np.degrees(np.arctan2(np.sin(a-b),np.cos(a-b)))))
def stats(errors):
    return {key:round(float(np.percentile(errors,p)),2) for key,p in (('median',50),('p95',95),('max',100))}
out={}
for case in cfg['cases']:
    run=folder('control',case);j=json.loads((study/f"same-frames-{case['seed']}.json").read_text())
    with np.load(run/'trajectory.npz') as t:
        times=t['time'];qs=t['qpos'];errors={k:{'xy':[],'yaw':[]} for k in ('13','8')}
        matched=0
        for row in j['rows']:
            if not row['fix13'] or not row['fix8']:continue
            i=int(np.argmin(abs(times-row['t'])));assert abs(times[i]-row['t'])<1e-5
            x,y,z=qs[i,:3];w,qx,qy,qz=qs[i,3:7]
            yaw=np.arctan2(2*(w*qz+qx*qy),1-2*(qy*qy+qz*qz))
            for k in errors:
                xy=np.linalg.norm(np.asarray(row['xyz'+k])[:2]-[x,y])*1000
                errors[k]['xy'].append(float(xy))
                errors[k]['yaw'].append(distance_yaw(yaw,row['yaw'+k]))
            matched+=1
    out[str(case['seed'])]=dict(run=run.name,trajectory_sha256=hashlib.sha256((run/'trajectory.npz').read_bytes()).hexdigest(),
                                jointly_estimated=matched,
                                errors={k:{'xy_mm':stats(v['xy']),'yaw_deg':stats(v['yaw'])} for k,v in errors.items()})
(study/'optical-errors.json').write_text(json.dumps(out,indent=2)+'\n')
print(out,flush=True)
