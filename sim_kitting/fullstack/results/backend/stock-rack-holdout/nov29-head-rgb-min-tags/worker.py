"""Run full physics on paired starts with one measured head RGB stream, preserving raw failures."""
import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

study=Path(__file__).resolve().parent
plan=json.loads((study/'protocol.json').read_text())
deploy=Path.home()/'.local/share/reel-to-real'
live=deploy/'latency-g7xzu7oS'
runs=live/'sim_kitting/fullstack/results/onboard'
tree=lambda name: deploy/('onboard-frozen-'+plan[name])
lease=Path.home()/'.cache/reel-to-real/onboard-gpu/0'

def freeze():
    if tree('candidate').exists():return
    with tempfile.TemporaryDirectory(dir=deploy) as tmp:
        dst=Path(tmp)/'tree'
        shutil.copytree(tree('control'),dst,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        v=dst/'sim_kitting/fullstack/onboard_vision.py'
        source=v.read_text();start=source.index('    # Printed, flush floor markings.');end=source.index('    return boards',start)
        changed=source[start:end];assert '(118,119,120,121)' in changed and changed.count('boards[')==1
        v.write_text(source[:start]+source[end:])
        (v.parent/'results/onboard-audit.json').unlink(missing_ok=True)
        dst.rename(tree('candidate'))

def run(root,*args):
    env={**os.environ,'PYTHONPATH':str(root),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MUJOCO_GL':'egl'}
    subprocess.run([str(root/'venv/bin/python'),'-u',*map(str,args)],env=env,cwd=root,check=True)

def reserved(root,*args):
    while True:
        with lease.open('a') as lock:
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:pass
            else:
                if json.loads((runs/'.station.json').read_text()).get('status') not in {'running','queued','rendering'}:
                    return run(root,*args)
        time.sleep(2)

def order(cohort,c):
    return runs/f"{plan[cohort]}-{c['seed']}-{plan['profile']}-s{c['source']:02d}"

if __name__=='__main__':
    freeze()
    if not (tree('candidate')/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
        reserved(tree('candidate'),'-m','sim_kitting.fullstack.onboard_qualification')
    for arm in ('control','candidate'):
        run(tree(arm),'-c',"from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners; from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; import json; a=json.loads((HERE/'results/onboard-audit.json').read_text()); assert a['passed'] and a['source_hashes']==fingerprints(); assert len(surveyed_tag_corners())=="+str(49 if arm=='control' else 45)+"; frozen_revision(HERE/'results/onboard',"+repr(plan[arm])+")")
    for c in plan['cases']:
        for arm in ('control','candidate'):
            target=order(arm,c);base=tree(arm)
            if not (target/'onboard-score.json').exists():
                if target.exists() and any(target.iterdir()):raise RuntimeError('Incomplete run retained for diagnosis: '+str(target))
                reserved(base,'-m','sim_kitting.fullstack.onboard_trials',target,'--profile',plan['profile'],'--source',c['source'],'--seed',c['seed'],'--cohort',plan[arm])
            if not (target/'sensor-replay.json').is_file():
                run(base,'-m','sim_kitting.fullstack.onboard_replay',target)
        run(tree('candidate'),study/'audit.py',order('control',c),order('candidate',c),study/(str(c['seed'])+'.json'))
    for c in plan['cases']:
        for arm in ('control','candidate'):
            target=order(arm,c)
            old=study.parent/'nov29-head-rgb-49'/(target.name+'-playback.json')
            if old.exists():continue
            receipt=study/(target.name+'-views.json')
            if not receipt.exists():
                reserved(live,study.parent/'nov29-all-cell-tag-comparison/view.py',target,receipt)
