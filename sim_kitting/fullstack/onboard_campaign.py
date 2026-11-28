"""Execute matched head-camera and optional wrist-camera trials on the 5090."""
import argparse
import fcntl
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
import time

from .onboard_trials import PROFILES, fingerprints

SEEDS = (83017, 96431)


def scene_seed(block, source):
    if source is None:
        return block
    stamp=f'reel-to-real/onboard/{block}/S{source:02d}'.encode()
    return int.from_bytes(sha256(stamp).digest()[:4], 'big')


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


def run_in_slot(dest, profile, seed, source, cohort, slot_number=None):
    # EGL and Warp cache scene allocations until process exit. Recycle the process
    # after each trial so long campaigns cannot take memory from the operator.
    leases = Path.home()/'.cache/reel-to-real/onboard-gpu'
    leases.mkdir(parents=True, exist_ok=True)
    args = [sys.executable, '-u', '-m', 'sim_kitting.fullstack.onboard_trials',
            str(dest), '--profile', profile, '--seed', str(seed), '--cohort', cohort]
    if source is not None:
        args += ['--source', str(source)]
    while not (dest/'onboard-score.json').is_file():
        for i in ([slot_number] if slot_number is not None else range(3)):
            with (leases/str(i)).open('a') as slot:
                try:
                    mode=fcntl.LOCK_EX if slot_number is not None else fcntl.LOCK_EX|fcntl.LOCK_NB
                    fcntl.flock(slot,mode)
                except BlockingIOError:
                    continue
                subprocess.run(args, check=True, pass_fds=(slot.fileno(),))
                return
        time.sleep(2)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('--cohort',required=True)
    p.add_argument('--seeds',type=int,nargs='+',default=SEEDS)
    p.add_argument('--profiles',choices=PROFILES,nargs='+',default=PROFILES)
    p.add_argument('--vary-lane-starts', action='store_true',
                   help='Derive a distinct randomized scene for each source cell within each block.')
    p.add_argument('--worker',type=int,default=0)
    p.add_argument('--workers',type=int,choices=range(1,9),default=1)
    p.add_argument('--gpu-slot',type=int,choices=range(4),
                   help='Reserve one experiment slot when sharing the GPU across frozen revisions.')
    a=p.parse_args()
    if not 0<=a.worker<a.workers:p.error('Worker index must be less than number of workers.')
    frozen_revision(a.root,a.cohort)
    cases=[(seed,source,profile) for seed in a.seeds for source in (None, *range(1,16)) for profile in a.profiles]
    for n,(seed,source,profile) in enumerate(cases):
        if n%a.workers!=a.worker:continue
        if a.vary_lane_starts:
            seed=scene_seed(seed,source)
        tag='shipment' if source is None else f's{source:02d}'
        dest=a.root/f'{a.cohort}-{seed}-{profile}-{tag}'
        run_in_slot(dest,profile,seed,source,a.cohort,a.gpu_slot)
        scored=json.loads((dest/'onboard-score.json').read_text())
        print(json.dumps({k:scored[k] for k in ('run_id','attempted','accepted','stop','sim_seconds')}),flush=True)


if __name__=='__main__':main()
