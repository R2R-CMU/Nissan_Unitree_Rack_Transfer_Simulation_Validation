"""Run four existing 49-tag work orders on the frozen color-only hardware profile."""
import fcntl
import json
import os
from pathlib import Path
import subprocess
import time

study=Path(__file__).resolve().parent
plan=json.loads((study/'protocol.json').read_text())
deploy=Path.home()/'.local/share/reel-to-real'
tree=deploy/('onboard-frozen-'+plan['cohort'])
live=deploy/'latency-g7xzu7oS'
runs=live/'sim_kitting/fullstack/results/onboard'
lease=Path.home()/'.cache/reel-to-real/onboard-gpu/2'

def run(base,*args):
    env={**os.environ,'PYTHONPATH':str(base),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MUJOCO_GL':'egl'}
    subprocess.run([str(base/'venv/bin/python'),'-u',*map(str,args)],cwd=base,env=env,check=True)

def reserved(base,*args):
    while True:
        with lease.open('a') as lock:
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:pass
            else:
                if json.loads((runs/'.station.json').read_text()).get('status') not in {'queued','rendering','running'}:
                    return run(base,*args)
        time.sleep(2)

def folder(order,profile):
    return runs/f"{plan['cohort']}-{order['seed']}-{profile}-s{order['source']:02d}"

if __name__=='__main__':
    # Qualification belongs to the exact same frozen source used by the four controls.
    run(tree,'-c',"from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; import json; "
        "from sim_kitting.fullstack.onboard_campaign import frozen_revision; "
        "a=json.loads((HERE/'results/onboard-audit.json').read_text());assert a['passed'] and a['source_hashes']==fingerprints();"
        "assert next(x for x in a['profiles'] if x['profile']=='head-rgb')['head_contains_depth'] is False;"
        "frozen_revision(HERE/'results/onboard','stock-noparttag-bb')")
    for order in plan['cases']:
        control=folder(order,plan['original_profile'])
        assert all((control/name).is_file() for name in ('sensor-replay.json','onboard-score.json','policy-head.mp4'))
        part=folder(order,plan['candidate_profile'])
        if not (part/'onboard-score.json').is_file():
            if part.exists() and any(part.iterdir()): raise RuntimeError('Retained incomplete case: '+str(part))
            reserved(tree,'-m','sim_kitting.fullstack.onboard_trials',part,'--profile',plan['candidate_profile'],
                     '--source',order['source'],'--seed',order['seed'],'--cohort',plan['cohort'])
        if not (part/'sensor-replay.json').is_file():run(tree,'-m','sim_kitting.fullstack.onboard_replay',part)
    for order in plan['cases']:
        part=folder(order,plan['candidate_profile'])
        receipt=study/(part.name+'-playback.json')
        if not receipt.is_file():reserved(live,study.parent/'nov29-all-cell-tag-comparison/view.py',part,receipt)
