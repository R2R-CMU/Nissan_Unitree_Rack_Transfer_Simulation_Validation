"""Collect a frozen pair on a team-priority slot and retain all failed or incomplete runs."""
import fcntl
import json
from pathlib import Path
import sys
import time

study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parent))
import trial
plan=json.loads((study/'protocol.json').read_text())
slot=int(sys.argv[1]);assert slot in (0,1,2)
trial.lease=trial.lease.with_name(str(slot))
reader=study.parent.parent/'nov29-all-cell-tag-comparison/view.py'
locks=study/'.jobs';locks.mkdir(exist_ok=True)
def measure(o):
    case=trial.run_folder(plan['cohort'],o);base=trial.run_folder(plan['baseline'],o)
    evidence=study/f"S{o['source']:02d}.json"
    if evidence.exists():return
    if o['source'] in plan['prior_reduced_sources']:
        existing=study.parent/evidence.name
        assert json.loads(existing.read_text())['seed']==o['seed']
        evidence.write_bytes(existing.read_bytes());return
    if not (case/'onboard-score.json').exists():
        if case.exists() and any(case.iterdir()):raise RuntimeError('Retaining interrupted job: '+str(case))
        print('Starting',case.name,flush=True)
        trial.reserved(trial.candidate,'-m','sim_kitting.fullstack.onboard_trials',case,'--profile',plan['profile'],'--source',o['source'],'--seed',o['seed'],'--cohort',plan['cohort'])
    if not (case/'sensor-replay.json').exists():trial.run(trial.candidate,'-m','sim_kitting.fullstack.onboard_replay',case)
    tmp=evidence.with_suffix('.pending')
    trial.run(trial.candidate,study.parent/'evidence.py',base,case,tmp)
    tmp.replace(evidence)
def movie(o):
    case=trial.run_folder(plan['cohort'],o);proof=study/(case.name+'-playback.json')
    if proof.exists():return
    if o['source'] in plan['prior_reduced_sources']:
        sourceproof=study.parent/(case.name+'-views.json')
        if not sourceproof.is_file():return
        proof.write_bytes(sourceproof.read_bytes());return
    tmp=proof.with_suffix('.pending')
    trial.reserved(trial.live,reader,case,tmp);tmp.replace(proof)
def job(o,fn):
    with (locks/(str(o['source'])+'.lock')).open('a') as lease:
        try:fcntl.flock(lease,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:return
        fn(o)
if __name__=='__main__':
    verify='from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; import json; m=json.loads((HERE/"results/onboard-audit.json").read_text()); assert m["passed"] and m["source_hashes"]==fingerprints();frozen_revision(HERE/"results/onboard","stock-noparttag-bb")'
    trial.run(trial.candidate,'-c',verify)
    while True:
        for o in plan['orders']:job(o,measure)
        if len(list(study.glob('S[0-9][0-9].json')))==15:break
        time.sleep(2)
    while len(list(study.glob('*-playback.json')))<15:
        for o in plan['orders']:job(o,movie)
        time.sleep(2)
