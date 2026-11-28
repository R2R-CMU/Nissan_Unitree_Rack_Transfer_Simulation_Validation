#!/usr/bin/env python3
"""Measure runtime cost of the fixed code policy and physics on this host CPU."""
import argparse
import json
from pathlib import Path
import platform
import resource
import sys
import time

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent.parent))
from sim_kitting import kitting_sim
from scenarios import PART_TYPES


def main():
    import numpy as np
    import mujoco
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workcell",choices=("bench","industrial"),default="industrial")
    workcell=parser.parse_args().workcell
    benchmark=[]
    sensor_samples=[]
    ik_samples=[]
    def timed(fn, records):
        def measure(*args,**kwargs):
            start=time.perf_counter_ns()
            result=fn(*args,**kwargs)
            records.append((time.perf_counter_ns()-start)/1e6)
            return result
        return measure
    sensor=kitting_sim.KittingSim._observe
    ik=kitting_sim.KittingSim._ik
    kitting_sim.KittingSim._observe=timed(sensor,sensor_samples)
    kitting_sim.KittingSim._ik=timed(ik,ik_samples)
    try:
        for i in range(12):
            p=PART_TYPES[i%3]
            job=kitting_sim.KittingSim(part_type=p,source_slot=i%3,target_slot=(i+1)%3,seed=55+i,workcell=workcell)
            try:
                # First three warm up all model classes. Startup and IK staging time excluded.
                if i==3:
                    sensor_samples.clear()
                    ik_samples.clear()
                start=time.perf_counter()
                cpu=time.process_time()
                job.command("start")
                while job.status=="running":
                    job.step(.10)
                wall=time.perf_counter()-start
                worker=time.process_time()-cpu
                if i>=3:
                    benchmark.append({"part_type":p,"status":job.status,"sim_s":job.snapshot()["cycle_time_s"],
                                      "wall_s":wall,"process_cpu_s":worker})
            finally:
                job.close()
    finally:
        kitting_sim.KittingSim._observe=sensor
        kitting_sim.KittingSim._ik=ik
    def stats(x):
        return {"n":len(x),"p50":float(np.percentile(x,50)),"p95":float(np.percentile(x,95)),"max":max(x)}
    maxrss=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    data={"workcell":workcell,"platform":platform.platform(),"architecture":platform.machine(),"mujoco":mujoco.__version__,
          "processing_device":"Host CPU","inference_calls":0,"token_usage":0,"trained_weights":0,
          "scope":"Single process, no rendering, no operator server. Nine warm trials after three model warmups. Whole-job timings include physics stepping, sensing, task code and actuator commands. Per-call times are host wall time; IK includes occasional episode initialization between measured jobs.",
          "peak_process_memory_mib":maxrss/(1024**2 if sys.platform=="darwin" else 1024),
          "runtime_wall_s_per_job":stats([r["wall_s"] for r in benchmark]),
          "runtime_cpu_s_per_job":stats([r["process_cpu_s"] for r in benchmark]),
          "sensor_wall_ms":stats(sensor_samples),"ik_wall_ms":stats(ik_samples),"samples":benchmark}
    dest=HERE/"results"/"compute.json"
    dest.parent.mkdir(exist_ok=True)
    dest.write_text(json.dumps(data,indent=2,allow_nan=False)+"\n")
    print({k:v for k,v in data.items() if k not in ("samples","scope")})

if __name__=="__main__":main()
