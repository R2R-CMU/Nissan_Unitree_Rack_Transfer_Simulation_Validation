"""Execute matched head-camera and optional wrist-camera trials on the 5090."""
import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import time

from .onboard_trials import PROFILES, fingerprints, run

SEEDS = (83017, 96431)


def frozen_revision(root, cohort):
    signature = fingerprints()
    root.mkdir(parents=True, exist_ok=True)
    with (root / ('.'+cohort+'-revision.json')).open('a+') as f:
        fcntl.flock(f,fcntl.LOCK_EX)
        f.seek(0)
        old = f.read()
        if old and json.loads(old)!=signature:
            raise RuntimeError('Code changed after this cohort started. Use a new cohort name.')
        if not old:
            json.dump(signature, f, indent=2)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('--cohort',required=True)
    p.add_argument('--seeds',type=int,nargs='+',default=SEEDS)
    p.add_argument('--profiles',choices=PROFILES,nargs='+',default=PROFILES)
    p.add_argument('--worker',type=int,default=0)
    p.add_argument('--workers',type=int,choices=range(1,9),default=1)
    a=p.parse_args()
    if not 0<=a.worker<a.workers:p.error('Worker index must be less than number of workers.')
    frozen_revision(a.root,a.cohort)
    cases=[(seed,source,profile) for seed in a.seeds for source in (None, *range(1,16)) for profile in a.profiles]
    for n,(seed,source,profile) in enumerate(cases):
        if n%a.workers!=a.worker:continue
        tag='shipment' if source is None else f's{source:02d}'
        dest=a.root/f'{a.cohort}-{seed}-{profile}-{tag}'
        scored=run(dest,profile,seed,source,a.cohort)
        print(json.dumps({k:scored[k] for k in ('run_id','attempted','accepted','stop','sim_seconds')}),flush=True)


if __name__=='__main__':main()
