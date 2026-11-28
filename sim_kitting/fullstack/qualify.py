"""Held-out rack-to-rack trials. One new free-base robot and work order per trial."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
import multiprocessing
from pathlib import Path
import platform
import statistics
import time

HERE=Path(__file__).parent
OUT=HERE/'results/qualification.json'
PARTS=('air_duct','a_pillar_trim','sill_trim')


def policy_hash():
    files=[HERE/'physics.py',HERE/'navigation.py',HERE.parent/'physics/vision.py',HERE.parent/'locomotion/walk_weights.npz']
    h=sha256()
    for p in files:
        h.update(p.name.encode());h.update(p.read_bytes())
    return h.hexdigest()


def trial(case):
    from .physics import RackJob
    part,source,target,seed=case
    job=RackJob(part,source,target,seed,use_navigation=True)
    try:
        while job.status=='running':
            job.step()
        out=job.summary()
        out.update(camera_fixes=job.nav.fixes,camera_frames=job.nav.frames)
        return out
    finally:
        job.nav.close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--repeats',type=int,default=2)
    p.add_argument('--workers',type=int,default=3)
    p.add_argument('--seed',type=int,default=9013)
    p.add_argument('--out',type=Path,default=OUT)
    a=p.parse_args()
    import mujoco
    import numpy as np
    if min(a.repeats,a.workers)<1: p.error('Repeats and workers must be positive')
    rng=np.random.default_rng(a.seed)
    jobs=[(part,src,dst,int(rng.integers(1,2**31))) for _ in range(a.repeats)
          for part in PARTS for src in range(3) for dst in range(3)]
    rng.shuffle(jobs)
    t=time.monotonic();version=policy_hash()
    a.out.parent.mkdir(parents=True,exist_ok=True)
    tmp=a.out.with_suffix('.partial.jsonl')
    def summarize(rows):
        times=[r['t'] for r in rows if r['success']]
        failures={}
        for r in rows:
            if not r['success']:
                reason=r['final_phase']
                failures[reason]=failures.get(reason,0)+1
        return {'n':len(rows),'passed':sum(r['success'] for r in rows),'clean':sum(r['clean_success'] for r in rows),
                'dropped':sum(r['part_dropped'] for r in rows),'median_success_s':statistics.median(times) if times else None,
                'failures_by_terminal_phase':failures}
    rows=[]
    with tmp.open('w') as f, ProcessPoolExecutor(a.workers,mp_context=multiprocessing.get_context('spawn')) as pool:
        for r in pool.map(trial,jobs):
            rows.append(r);f.write(json.dumps(r)+'\n');f.flush()
            print(len(rows),r['part'],r['source_slot'],r['target_slot'],r['success'],r['final_phase'],flush=True)
    if policy_hash()!=version:
        raise SystemExit('Controller changed during this suite. Retain development traces and rerun for comparable results.')
    traces=a.out.with_name(a.out.stem+'-trials.jsonl')
    tmp.replace(traces)
    result={'scope':'One floating G1 with contact-driven manipulation, optical navigation and Unitree gait. Native MuJoCo.',
            'engine':mujoco.__version__,'platform':platform.machine(),'gait':'Unitree RL Gym G1',
            'design':'All three part types and all nine ordered source/target slot pairs. Random initial part x/y and yaw, fresh independent seeds.',
            'seed':a.seed,'policy_sha256':version,'trials_file':traces.name,
            'trials_sha256':sha256(traces.read_bytes()).hexdigest(),'wall_s':round(time.monotonic()-t,2),
            'overall':summarize(rows),'by_part':{part:summarize([r for r in rows if r['part']==part]) for part in PARTS}}
    temp=a.out.with_suffix('.tmp');temp.write_text(json.dumps(result,indent=2)+'\n');temp.replace(a.out)
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    main()
