"""Publish complete orders, keeping parts still in the source rack in the denominator."""
import json
from pathlib import Path
from statistics import median
import sys
study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parents[2]/"nov29-entry-progress"))
from station import proof

def report():
    plan=json.loads((study/"protocol.json").read_text())
    comparisons=[json.loads((study/f"pair-{seed}.json").read_text()) for seed in plan["seeds"]]
    groups={}
    table=[]
    for arm,label in [("control","13 rack signs"),("candidate","Nine rack signs")]:
        scores=[p[arm]["score"] for p in comparisons]
        requested=sum(v["requested"] for v in scores)
        attempted=sum(v["attempted"] for v in scores)
        placed=sum(v["completed_without_help"] for v in scores)
        elapsed=sum(v["sim_seconds"] for v in scores)
        times=[r["cycle_seconds"] for v in scores for r in v["by_order"] if r["accepted"] and not r["operator_intervention"]]
        groups[arm]=dict(orders=len(scores),whole_orders_completed=sum(v["completed_without_help"]==v["requested"] for v in scores),
                         parts_ordered=requested,parts_attempted=attempted,unattempted=requested-attempted,placed=placed,
                         drops=sum(v["drops"] for v in scores),interventions=sum(v["operator_interventions"] for v in scores),
                         elapsed_s=round(elapsed,3),median_success_s=median(times) if times else None,
                         successful_cycle_times_s=times,unaided_parts_per_sim_minute=round(60*placed/elapsed,4))
        for s in scores:
            film=proof(s["run_id"])
            assert film and film["view_count"]==8
            assert s["provenance"]["physics_resets"]==0 and sum(s["training_episodes"].values())==0
            assert "14900K" in s["hardware"]["inference_device"] and "5090" in s["hardware"]["physics_device"]
            attempted_rows=[r for r in s["by_order"] if r["attempted"]]
            r=attempted_rows[-1]
            link=f"http://100.122.29.80:8770/history?run={s['run_id']}&camera=grip"
            table.append(f"| {s['seed']} | {label} | {s['completed_without_help']}/{s['attempted']}/{s['requested']} | {s['drops']} | {s['operator_interventions']} | S{r['source']:02d} → D{r['destination']:02d} | [{s['sim_seconds']:.2f} s]({link}) |")
    lines=["# Can a nine-sign layout finish a mixed shipment?","",
           "Each order requests all 15 parts, starting with a B-pillar, a hatch trim and a back-door trim. The robot keeps its pose and the rack inventory between transfers. It stops when an operator is needed.","",
           "| Start | Setup | Placed / tried / ordered | Drops | Needed help | Last transfer attempted | Time to stop |","|---|---|---:|---:|---:|---|---:|",*table,"",
           "| Setup | Complete shipments | Unaided placements / attempts | Unattempted parts | Unaided parts per simulated minute |","|---|---:|---:|---:|---:|"]
    for k,label in [("control","13 rack signs"),("candidate","Nine rack signs")]:
        a=groups[k]
        lines.append(f"| {label} | {a['whole_orders_completed']}/{a['orders']} | {a['placed']}/{a['parts_attempted']} | {a['unattempted']} of {a['parts_ordered']} | {a['unaided_parts_per_sim_minute']:.3f} |")
    lines+=["","Both layouts used fixed AprilTag 36h11 markers on the racks. Both controllers used one head color camera, joint encoders, an IMU and the same 15 physical parts with four colored pickup-face dots and side paint. Neither layout used printed signs on the parts. Each seed starts with identical robot and inventory states. All commands reproduced from the recorded sensor inputs, and all eight movies in each order reached its terminal frame.",
            "","These are proxy parts and racks. New task-specific training episodes were zero for human video, teleoperation and simulation. The i9-14900K ran the code policy and vision. The RTX 5090 ran the simulation and cameras.",
            "","[Compare the orders on the team station](http://100.122.29.80:8770/onboard?test=nine-orders#rack-tests)"]
    contact=json.loads((study/"terminal-load.json").read_text())
    lines+=["","## What stopped the nine-sign shipments","","Both orders stopped when the head camera could no longer verify the load. We reconstructed contact over the final 0.30 seconds of each order. The part was still pinched between the thumb and an opposing finger, clear of the rack and floor, in both cases.",""]
    for r in contact:
        assert r["independent_terminal_state"]=="held_between_fingers_clear_of_surroundings"
        lines.append(f"- S{r['source']:02d}: {r['relative_position_span_mm']:.2f} mm of motion relative to the hand. [Original head view]({r['head_camera']})")
    lines+=["","![Controller head camera and hand replay at the final exposure](head-and-hand-at-stop.jpg)"]
    (study/"README.md").write_text("\n".join(lines)+"\n")
    (study/"results.json").write_text(json.dumps(groups,indent=2)+"\n")
    print(groups,flush=True)
if __name__=="__main__":report()
