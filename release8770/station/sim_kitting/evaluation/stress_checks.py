#!/usr/bin/env python3
"""Measure sensitivity to previously untested starting orientations, separately from acceptance."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from math import radians
from pathlib import Path
from evaluate import execute
from scenarios import Scenario, PART_TYPES, seed_for
from sim_kitting.physics.scene import RACK_X, SHELF_Z, PARTS, slot_y


def one(arguments):
    part,index,yaw,workcell=arguments
    slot=index%3
    target=(slot+1)%3
    name=f"orientation-stress-01/{part}/{yaw:+d}"
    seed=seed_for(name)
    x_offset=.02 if index%2==0 else -.02
    y_offset=.028 if index%2==0 else -.028
    center=[RACK_X+x_offset,slot_y(slot)+y_offset,SHELF_Z+PARTS[part]["half"][2]+.0001]
    pose={"xyz":center,"yaw":radians(yaw)}
    r=execute(Scenario(name,"stress",seed,part,slot,target),.02,60,initial_pose=pose,workcell=workcell)
    return {"part":part,"seed":seed,"slot":slot,"target":target,"start_yaw_deg":yaw,"x_offset_m":x_offset,
            "y_offset_m":y_offset,"status":r["status"],"lift_mm":r.get("max_part_lift_mm"),
            "initial_contacts":r.get("initial_contacts",[]),
            "starts_against_panel":any("divider" in n or "roof" in n for n in r.get("initial_contacts",[])),
            "success":r["transfer_success"],"final_error_mm":r.get("final_error_mm"),
            "source_estimate_error_deg":(r.get("pose_sample") or {}).get("orientation_error_deg"),
            "events":[(e["type"],e.get("reason")) for e in r.get("events",[]) if e["type"] in ("fault_detected","operator_requested")]}


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workcell",choices=("bench","industrial"),default="industrial")
    args=cli.parse_args()
    yaws=(-60,-30,-15,15,30,60)
    work=[(part,i,yaw,args.workcell) for part in PART_TYPES for i,yaw in enumerate(yaws)]
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows=list(pool.map(one,work))
    out={"workcell":args.workcell,"protocol":"Same fixture and code policy. Test offsets ±20 mm in depth and ±28 mm across the slot, with yaw outside the nominal ±8.6° range. Do not pool with acceptance rates.",
         "tests":len(rows),"successes":sum(r["success"] for r in rows),"cases":rows}
    dest=Path(__file__).resolve().parent/"results"/"orientation-stress.json"
    dest.parent.mkdir(exist_ok=True)
    dest.write_text(json.dumps(out,indent=2,allow_nan=False)+"\n")
    print({k:v for k,v in out.items() if k!="cases"})

if __name__=="__main__":main()
