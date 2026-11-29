"""Run predeclared matched orders on a reserved background slot with priority for team orders."""
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import time

study=Path(__file__).resolve().parent
plan=json.loads((study/'protocol.json').read_text())
slot=int(sys.argv[1])
assert slot in (1,2)
projects=Path.home()/'.local/share/reel-to-real'
live=projects/'latency-g7xzu7oS'
frozen=projects/'onboard-frozen-stock-tags94-ba'
baseline=projects/'onboard-frozen-stock-pilot-am'
onboard=live/'sim_kitting/fullstack/results/onboard'
reservation=Path.home()/'.cache/reel-to-real/onboard-gpu'/str(slot)
audit_script=study.parent/'nov29-tag-layout/verify_layout.py'
get=lambda p:json.loads(p.read_text())
def command(tree,args):
    subprocess.run([str(tree/'venv/bin/python'),'-u',*map(str,args)],cwd=tree,check=True,
        env={**os.environ,'PYTHONPATH':str(tree),'MUJOCO_GL':'egl','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'})
def acquire(fn):
    while True:
        with reservation.open('a') as lock:
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:pass
            else:
                if get(onboard/'.station.json').get('status') not in {'running','rendering','queued'}:
                    fn();return
        time.sleep(2)
def folder(order,cohort):
    return onboard/f"{cohort}-{order['seed']}-head-rgbd-s{order['source']:02d}"
def check(tree,run):
    target=study/(run.name+'-audit.json')
    if target.exists():return
    history=study.parent/'nov29-tag-layout'/target.name
    if history.exists():
        assert get(history)['run']==run.name
        target.write_bytes(history.read_bytes());return
    if not (run/'sensor-replay.json').exists():command(tree,['-m','sim_kitting.fullstack.onboard_replay',run])
    command(tree,[audit_script,run,target])
def archive_issue(run):
    # Avoid replacing any recorded evidence after an unexpected interrupted attempt.
    if run.is_dir() and not (run/'onboard-score.json').is_file() and any(run.iterdir()):
        raise RuntimeError('Retained incomplete run, inspect before recovery: '+str(run))
def run_order(order):
    out=folder(order,plan['cohort'])
    if not (out/'onboard-score.json').exists():
        archive_issue(out)
        def simulate():
            print('Starting',out.name,flush=True)
            command(frozen,['-m','sim_kitting.fullstack.onboard_trials',out,'--source',order['source'],
                            '--seed',order['seed'],'--profile',plan['profile'],'--cohort',plan['cohort']])
        acquire(simulate)
    check(frozen,out)
    check(baseline,folder(order,plan['baseline']))
def film(order):
    out=folder(order,plan['cohort'])
    def render():
        command(live,[study/'view.py',out,study/(out.name+'-playback.json')])
    acquire(render)
if __name__=='__main__':
    command(frozen,['-c','from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; import json; audit=json.loads((HERE/"results/onboard-audit.json").read_text()); assert audit["passed"] and audit["source_hashes"]==fingerprints();frozen_revision(HERE/"results/onboard","stock-tags94-ba")'])
    all_orders=plan['orders']
    new=[o for o in all_orders if o['source'] not in plan['prior_reduced_sources']]
    prior=[o for o in all_orders if o['source'] in plan['prior_reduced_sources']]
    chosen=prior[slot-1::2]+new[slot-1::2]
    for order in chosen:run_order(order)
    for order in chosen:film(order)
