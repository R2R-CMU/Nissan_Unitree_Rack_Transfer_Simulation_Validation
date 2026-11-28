#!/usr/bin/env python3
"""Measure control acknowledgements and actual simulated braking on moving jobs."""

from __future__ import annotations

import argparse
import json
from math import dist
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent))
from scenarios import PART_TYPES, seed_for


SAMPLE_S = 0.02
LINEAR_TOL_M_S = 0.001
ANGULAR_TOL_RAD_S = 0.01


def velocities(sim):
    import mujoco as mj
    import numpy as np
    # Every joint contributes. Free-body quaternions have three angular DOFs.
    linear = []
    angular = []
    for j in range(sim.model.njnt):
        addr = sim.model.jnt_dofadr[j]
        jt = sim.model.jnt_type[j]
        if jt == mj.mjtJoint.mjJNT_FREE:
            linear.append(float(np.linalg.norm(sim.data.qvel[addr:addr+3])))
            angular.append(float(np.linalg.norm(sim.data.qvel[addr+3:addr+6])))
        elif jt == mj.mjtJoint.mjJNT_BALL:
            angular.append(float(np.linalg.norm(sim.data.qvel[addr:addr+3])))
        elif jt == mj.mjtJoint.mjJNT_HINGE:
            angular.append(abs(float(sim.data.qvel[addr])))
        elif jt == mj.mjtJoint.mjJNT_SLIDE:
            linear.append(abs(float(sim.data.qvel[addr])))
    return max(linear,default=0.0),max(angular,default=0.0)


def moving_job(case_number, attempt=0, workcell="industrial"):
    from sim_kitting.kitting_sim import KittingSim
    return KittingSim(part_type=PART_TYPES[case_number%3],seed=seed_for(f"control-01/{case_number}/{attempt}"),
                      source_slot=case_number%3, target_slot=(2*case_number)%3,workcell=workcell)


def trial(case_number, mode, attempt=0, workcell="industrial"):
    sim=moving_job(case_number,attempt,workcell)
    row={"number":case_number,"part_type":PART_TYPES[case_number%3],"command":mode,"seed":sim.seed}
    try:
        wall=time.perf_counter()
        sim.command("start")
        start_status=sim.snapshot()["status"]
        row.update(start_ack_wall_s=time.perf_counter()-wall,start_report=start_status)
        # Start braking at different points in navigation, reach, lift, loaded
        # transport, place and return. Wait for observed motion in each window.
        windows=(.12,.72,1.24,2.05,2.62,3.45,4.4,5.32,6.7,8.8,10.35,13.9)
        if workcell in ("industrial","open_tote"):
            windows=(.12,1.24,2.72,3.7,5.7,6.55,7.55,8.8,10.6,14.95,16.32,20.75)
        after=windows[case_number % len(windows)]
        while sim.data.time<40:
            sim.step(0.04)
            snapshot=sim.snapshot()
            lv,av=velocities(sim)
            if snapshot["sim_time"]>=after and (lv>0.02 or av>0.1):
                break
            if snapshot["status"]!="running":break
        moving=(lv>0.02 or av>0.1) and snapshot["status"]=="running"
        initial=float(sim.data.time)
        row.update(motion_confirmed=bool(moving),t_command_s=initial,
                   phase_before=snapshot["phase"],linear_before_m_s=lv,angular_before_rad_s=av)
        if not moving:
            row["precondition_failure"] = snapshot["status"]
            return row
        wall=time.perf_counter()
        sim.command(mode)
        row["report"]=sim.snapshot()["status"]
        row["ack_wall_s"]=time.perf_counter()-wall
        samples=[]
        base=sim.snapshot()["base_xyz"]
        for _ in range(40):
            sim.step(SAMPLE_S)
            snapshot=sim.snapshot()
            elapsed=float(sim.data.time)-initial
            lv,av=velocities(sim)
            dt=elapsed - (samples[-1][0] if samples else 0.0)
            base_v=dist(base,snapshot["base_xyz"])/dt if dt>0 else 0.
            base=snapshot["base_xyz"]
            samples.append([elapsed, max(lv,base_v), av])
        stable=None
        for i,(elapsed,lv,av) in enumerate(samples):
            if samples[-1][0]-elapsed<0.2-1e-7:
                break
            if all(l<=LINEAR_TOL_M_S and a<=ANGULAR_TOL_RAD_S for _,l,a in samples[i:]):
                stable=elapsed
                break
        row.update(simulated_time_after_s=samples[-1][0],braking_samples=samples,
                   time_to_sustained_rest_s=stable,
                   stopped_in_0_5s=bool(moving and stable is not None and stable<=.5+1e-7),
                   report_matches=(row["report"]==("estopped" if mode=="estop" else "stopped")))
        if mode=="estop":
            # An ordinary start or resume must not clear a latched emergency stop.
            for cmd in ("resume","start"):
                try: sim.command(cmd)
                except (ValueError,RuntimeError): pass
            row["estop_latched"]=sim.snapshot()["status"]=="estopped"
        return row
    finally:
        sim.close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workcell",choices=("bench","industrial","open_tote"),default="industrial")
    p.add_argument("--trials",type=int,default=12,help="Count per command")
    p.add_argument("--output",type=Path,default=HERE/"results"/"control.json")
    args=p.parse_args()
    if args.trials<1:p.error("trials must be positive")
    rows=[]
    missed=[]
    for mode in ("stop","estop"):
        for i in range(args.trials):
            for attempt in range(3):
                row=trial(i,mode,attempt,args.workcell)
                if row["motion_confirmed"]:
                    rows.append(row)
                    break
                missed.append(row)
    estops=[r for r in rows if r["command"]=="estop"]
    regular=[r for r in rows if r["command"]=="stop"]
    out={"workcell":args.workcell,"simulation_step_s":SAMPLE_S,"linear_tolerance_m_s":LINEAR_TOL_M_S,
         "angular_tolerance_rad_s":ANGULAR_TOL_RAD_S,"rest_observation_s":0.2,
         "estop":{"trials":len(estops),"moving":sum(r['motion_confirmed'] for r in estops),
                  "within_0_5s":sum(r["stopped_in_0_5s"] for r in estops),
                  "latch_held":sum(r["estop_latched"] for r in estops)},
         "ordinary_stop":{"trials":len(regular),"correct_state":sum(r['report_matches'] for r in regular)},
         "precondition_failures":missed,"planned_trials_per_command":args.trials,"trials":rows}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(out,indent=2,allow_nan=False)+"\n")
    print(json.dumps({k:v for k,v in out.items() if k!="trials"},indent=2))

if __name__=="__main__":main()
