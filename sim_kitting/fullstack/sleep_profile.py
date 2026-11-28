"""Measure a fully stocked single world on MJWarp 4 with automatic sleeping islands."""
import argparse
import json
from pathlib import Path
import time

import mujoco
import numpy as np
import warp as wp

from .compact_job import CompactJob
from .factory_cycle import factory_engine


def run(seconds, output):
    job = CompactJob(count=1, seed=0)
    engine = factory_engine(job)
    job.step_fn = engine
    samples = []
    begin = time.perf_counter()
    last = begin
    last_sim = float(job.data.time)
    while job.status == 'running' and job.data.time < seconds:
        job.step()
        sim = float(job.data.time)
        if sim - last_sim >= .49 or job.status != 'running':
            now = time.perf_counter()
            active = int(engine.data.nv_awake.numpy()[0])
            overflow = np.asarray(engine.data.overflow.numpy()).tolist()
            samples.append(dict(sim_s=round(sim,3), real_time_factor=round((sim-last_sim)/(now-last),3),
                                awake_dofs=active, total_dofs=job.model.nv, overflow=overflow,
                                phase=job.phase))
            print(samples[-1],flush=True)
            output.write_text(json.dumps(dict(samples=samples, wall_s=now-begin),indent=2)+'\n')
            last=now; last_sim=sim
    job.nav.close()


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds',type=float,default=4)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    run(a.seconds,a.output)
