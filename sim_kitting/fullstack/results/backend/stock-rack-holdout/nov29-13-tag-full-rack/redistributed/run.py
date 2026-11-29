"""Run the six held-out starts only after the marker selection and calibration are frozen."""
import argparse
import fcntl
import json
import time
from qualify import plan, study, tree, worker


def run(lane):
    worker.lease=worker.lease.with_name(str(lane))
    cases=plan['cases'][lane::3]
    for case in cases:
        target=worker.runs/f"{plan['candidate']}-{case['seed']}-head-rgb-s{case['source']:02d}"
        if not (target/'onboard-score.json').is_file():
            if target.exists() and any(target.iterdir()):raise RuntimeError(f'Interrupted earlier attempt retained at {target}')
            worker.reserved(tree('candidate'),'-m','sim_kitting.fullstack.onboard_trials',target,
                            '--profile',plan['profile'],'--seed',case['seed'],'--source',case['source'],'--cohort',plan['candidate'])
        if not (target/'sensor-replay.json').is_file():
            worker.run(tree('candidate'),'-m','sim_kitting.fullstack.onboard_replay',target)
        time.sleep(2)
    for case in cases:
        target=worker.runs/f"{plan['candidate']}-{case['seed']}-head-rgb-s{case['source']:02d}"
        receipt=study/(target.name+'-views.json')
        if not receipt.exists():
            tmp=receipt.with_suffix('.writing')
            worker.reserved(worker.live,study.parents[1]/'nov29-all-cell-tag-comparison/view.py',target,tmp)
            tmp.replace(receipt)
        time.sleep(2)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('lane',type=int,choices=(0,1,2));lane=parser.parse_args().lane
    with (study/f'.lane-{lane}.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(lane)
