"""Runner for protocol.json (single cohort, per-case profile and folder suffix). Lease + station-status check before
each launch (as dec03-orders-shelf-signs/run.py). Usage: R2R_WORKER=k R2R_WORKERS=n R2R_LEASE=L python3 run.py"""
import fcntl, json, os, subprocess, sys, time
from pathlib import Path
study=Path(__file__).resolve().parent; plan=json.loads((study/'protocol.json').read_text())
deploy=Path.home()/'.local/share/reel-to-real'; runs=deploy/'latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
lease=Path.home()/'.cache/reel-to-real/onboard-gpu'/os.environ['R2R_LEASE']
WORKER,WORKERS=int(os.environ.get('R2R_WORKER',0)),int(os.environ.get('R2R_WORKERS',1))
root=deploy/('onboard-frozen-'+plan['cohort'])
def run(*args):
    env={**os.environ,'PYTHONPATH':str(root),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MUJOCO_GL':'egl'}
    return subprocess.run([str(root/'venv/bin/python'),'-u',*map(str,args)],env=env,cwd=root)
def reserved(*args):
    while True:
        with lease.open('a') as lock:
            try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError: pass
            else:
                if json.loads((runs/'.station.json').read_text()).get('status') not in {'running','queued','rendering'}:
                    return run(*args)
        time.sleep(2)
def gpu():
    try: return subprocess.run(['nvidia-smi','--query-gpu=utilization.gpu','--format=csv,noheader,nounits'],capture_output=True,text=True).stdout.strip()
    except Exception: return None
log=(study/('launches-%d.jsonl'%WORKER)).open('a')
note=lambda **row:(log.write(json.dumps(dict(wall=time.strftime('%Y-%m-%dT%H:%M:%S%z'),**row))+'\n'),log.flush())
check=("from sim_kitting.fullstack.onboard_campaign import frozen_revision;from sim_kitting.fullstack.onboard_trials import HERE,fingerprints;import json;"
       "a=json.loads((HERE/'results/onboard-audit.json').read_text());assert a['passed'] and a['source_hashes']==fingerprints();frozen_revision(HERE/'results/onboard',%r)"%plan['cohort'])
if run('-c',check).returncode: sys.exit('Audit or frozen revision mismatch')
pairs=[plan['cases'][i:i+2] for i in range(0,len(plan['cases']),2)]
ordered=[c for k,pr in enumerate(pairs) if k%WORKERS==WORKER for c in (pr if k%2==0 else pr[::-1])]   # both arms of a seed back to back; which goes first alternates
for case in ordered:
    target=runs/f"{plan['cohort']}-{case['seed']}-{case['profile']}-shipment{case['suffix']}"
    if (target/'onboard-score.json').exists(): continue
    if target.exists() and any(target.iterdir()): note(event='partial_retained',run=target.name); continue
    begin=time.time(); g=gpu()
    code=reserved('-m','sim_kitting.fullstack.onboard_trials',target,'--profile',case['profile'],'--seed',case['seed'],'--cohort',plan['cohort']).returncode
    note(event='trial',arm=case['arm'],kind=case['kind'],run=target.name,returncode=code,wall_s=round(time.time()-begin,1),gpu_util_at_launch=g)
note(event='protocol_pass_complete')
