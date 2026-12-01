"""Development harness: a two-part order (R2R_DEV_SOURCES, default S05 then S06) to reproduce the empty walk between
orders in a short run. Usage: walk_pilot.py <cohort> <label> [n]. Prints, per run, whether the robot left the cell."""
import hashlib, json, os, sys, importlib.util
from pathlib import Path
import numpy as np
study=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('run',study/'run.py'); run=importlib.util.module_from_spec(spec); spec.loader.exec_module(run)
cohort,label=sys.argv[1],sys.argv[2]; n=int(sys.argv[3]) if len(sys.argv)>3 else 1; tree=run.tree(cohort); PROFILE=os.environ.get('R2R_PROFILE','head-wrist-rgbd')
os.environ.setdefault('R2R_DEV_SOURCES','5,6')
if not (tree/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
    assert run.reserved(tree,'-m','sim_kitting.fullstack.onboard_qualification').returncode==0
for k in range(n):
    seed=int.from_bytes(hashlib.sha256(f'reel-to-real/claude-lead/dev-pilot/{label}/walk-{k}'.encode()).digest()[:4],'big')
    target=run.runs/f'{cohort}-walk-{seed}-{PROFILE}-shipment'
    if not (target/'onboard-score.json').exists():
        run.reserved(tree,'-m','sim_kitting.fullstack.onboard_trials',target,'--profile',PROFILE,'--seed',seed,'--cohort',cohort+'-walk')
    try:
        s=json.loads((target/'onboard-score.json').read_text()); tr=np.load(target/'trajectory.npz',allow_pickle=True); q=tr['qpos']; t=tr['time']
        x,y=q[:,4],q[:,5]; tilt=np.degrees(np.arccos(np.clip(1-2*(x*x+y*y),-1,1)))
        away=bool(q[-1,0]<-1.6 or q[-1,0]>1.2 or q[-1,1]<-1.6 or q[-1,1]>3.2 or q[-1,2]<.6)
        print(json.dumps(dict(run=target.name,sources=os.environ['R2R_DEV_SOURCES'],attempted=s['attempted'],accepted=s['accepted'],stop=s['stop'],sim_s=s['sim_seconds'],runaway=away,max_tilt=round(float(tilt.max()),1),final=np.round(q[-1,:3],2).tolist())),flush=True)
    except Exception as e: print(json.dumps(dict(run=target.name,error=str(e)[:100])),flush=True)
