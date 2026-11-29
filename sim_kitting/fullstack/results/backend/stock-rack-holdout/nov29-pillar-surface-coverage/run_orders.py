"""Execute selected full-source orders once under the station's operator-priority lease."""
import fcntl
import json
from pathlib import Path
import sys
import time

study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parent/'nov29-head-rgb-min-tags'))
import worker
spec=json.loads((study/'protocol.json').read_text())
def tree(arm):
    return worker.deploy/('onboard-frozen-'+spec[arm])
def target(arm,case):
    return worker.runs/f"{spec[arm]}-{case['seed']}-head-rgb-s{case['source']:02d}"
def reserved(base,*args):
    while True:
        with worker.lease.open('a') as f:
            fcntl.flock(f,fcntl.LOCK_EX)
            if json.loads((worker.runs/'.station.json').read_text()).get('status') not in ('running','queued','rendering'):
                return worker.run(base,*args)
        time.sleep(2)
def main():
    for arm in ('control','candidate'):
        check=("import json; from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; "
               "from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners; "
               "a=json.loads((HERE/'results/onboard-audit.json').read_text()); assert a['passed'] and a['source_hashes']==fingerprints(); "
               "assert sorted(surveyed_tag_corners())==[106,107,110,197,198,199,302,307,309,312,337,339,344]; "
               f"frozen_revision(HERE/'results/onboard',{spec[arm]!r})")
        worker.run(tree(arm),'-c',check)
    for i,case in enumerate(spec['cases']):
        for arm in (('control','candidate') if i%2==0 else ('candidate','control')):
            run=target(arm,case)
            if not (run/'onboard-score.json').exists():
                if run.is_dir() and any(run.iterdir()):raise RuntimeError('Prior partial run retained: '+run.name)
                reserved(tree(arm),'-m','sim_kitting.fullstack.onboard_trials',run,'--source',case['source'],'--seed',case['seed'],'--profile',spec['profile'],'--cohort',spec[arm])
            if not (run/'sensor-replay.json').exists():
                worker.run(tree(arm),'-m','sim_kitting.fullstack.onboard_replay',run)
        worker.run(tree('candidate'),study/'compare_pair.py',target('control',case),target('candidate',case),study/(str(case['seed'])+'.json'))
    for case in spec['cases']:
        for arm in ('control','candidate'):
            run=target(arm,case);receipt=study/(run.name+'-views.json')
            if not receipt.is_file():
                reserved(worker.live,study.parent/'nov29-all-cell-tag-comparison/view.py',run,receipt)
            time.sleep(2)
if __name__=='__main__':main()
