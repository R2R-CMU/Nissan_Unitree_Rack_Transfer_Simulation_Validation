#!/usr/bin/env python3
"""Negative controls for the independent scorer and the code policy's sensor dependency."""
import argparse
import json
import math
from pathlib import Path

from evaluate import execute, fixture_goal, read_part
from scenarios import Scenario


def main():
    from sim_kitting import kitting_sim
    from sim_kitting.kitting_sim import KittingSim
    here=Path(__file__).resolve().parent
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workcell",choices=("bench","industrial","open_tote"),default="industrial")
    workcell=parser.parse_args().workcell
    trial=execute(Scenario("timeout-control","control",82,"air_duct",0,2),.02,.2,workcell=workcell)
    assert trial["timed_out"] and not trial["transfer_success"] and not trial["physical_transfer"]
    sim=KittingSim(part_type="air_duct",source_slot=1,target_slot=2,seed=18,workcell=workcell)
    try:
        sim.command("start")
        while sim.snapshot()["status"]=="running":
            sim.step(.2)
        final,_=read_part(sim)
        right=1000*math.dist(final,fixture_goal(sim,2))
        wrong=1000*math.dist(final,fixture_goal(sim,1))
        assert sim.snapshot()["status"]=="completed" and right<50 and wrong>50
        import mujoco
        part_free=sim.model.joint("part_free").type[0]==mujoco.mjtJoint.mjJNT_FREE
        assert part_free and sim.model.neq == 0
    finally:
        sim.close()
    # Replace only the sensor input in this isolated process. The code policy
    # must detect the missing reading and must not pick from ground truth.
    original=KittingSim._observe
    try:
        KittingSim._observe=lambda *args,**kwargs: None
        blind=execute(Scenario("source-sensor-unavailable","control",83,"sill_trim",1,2),.02,30,workcell=workcell)
    finally:
        KittingSim._observe=original
    assert blind["status"]=="needs_operator" and blind["attempts"]==0 and not blind["transfer_success"]
    result={"workcell":workcell,"interrupted_at_0_2_s":{"timed_out":trial["timed_out"],"scored_transfer":trial["transfer_success"]},
            "alternate_slot":{"commanded_slot":2,"error_to_commanded_mm":right,
                              "wrong_slot":1,"error_to_wrong_slot_mm":wrong},
            "free_part_joint":bool(part_free),"model_equality_constraints":int(sim.model.neq),
            "source_sensor_disabled":{"terminal":blind["status"],"attempts":blind["attempts"],
                                      "requested_operator":blind["operator_requested"],"transfer":blind["transfer_success"]}}
    if workcell=="industrial":
        # Feed an intentionally impossible trajectory to the observer, in a separate
        # world with no controller or scoring effect on the measured transfer suite.
        import numpy as np
        from passage import Opening, PassageAudit
        fake=KittingSim(seed=1,workcell=workcell,part_type="air_duct",source_slot=0,target_slot=2)
        try:
            source=Opening.from_site(fake,"source",0)
            target=Opening.from_site(fake,"target",2)
            audit=PassageAudit(fake,source,target)
            addr=fake.model.joint("part_free").qposadr[0]
            high=source.top+.01
            for opening,ramp in [(source,np.linspace(.36,.03,16)),(target,np.linspace(.03,.36,16))]:
                for x in ramp:
                    fake.data.qpos[addr:addr+3]=[x,(opening.left+opening.right)/2,high]
                    fake.data.qpos[addr+3:addr+7]=[1,0,0,0]
                    mujoco.mj_forward(fake.model,fake.data)
                    audit.sample(fake)
            audit.release(fake)
            bad=audit.result()
            assert bad["source_cross_samples"] and bad["target_cross_samples"]
            assert bad["source_min_edge_clearance_mm"] < 0 and not bad["cleared_both_openings"]
            result["synthetic_path_through_roof"]={"rejected":True,"source_crossings":bad["source_cross_samples"],
                                                     "source_margin_mm":bad["source_min_edge_clearance_mm"]}
        finally:
            fake.close()
    elif workcell=="open_tote":
        import numpy as np
        from passage import Opening, PassageAudit
        fake=KittingSim(seed=1,workcell=workcell,part_type="air_duct",source_slot=0,target_slot=2)
        try:
            source=Opening.from_site(fake,"source",0)
            tar=Opening.from_site(fake,"target",2)
            audit=PassageAudit(fake,source,tar)
            addr=fake.model.joint("part_free").qposadr[0]
            # Read the original resting height and pull straight through a solid side.
            for x in np.linspace(.36,-.03,45):
                fake.data.qpos[addr]=x
                mujoco.mj_forward(fake.model,fake.data)
                audit.sample(fake)
            bad=audit.result()
            assert not bad["cleared_both_openings"] and not bad["source_cross_samples"]
            assert bad["minimum_above_tote_front_mm"] < -30
            result["synthetic_path_through_tote_wall"]={"rejected":True,"rim_clearance_mm":bad["minimum_above_tote_front_mm"]}
        finally:
            fake.close()
    dest=here/"results"/("open_tote" if workcell=="open_tote" else ".")/"negative-controls.json"
    dest.parent.mkdir(exist_ok=True,parents=True)
    dest.write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result))

if __name__=="__main__":
    main()
