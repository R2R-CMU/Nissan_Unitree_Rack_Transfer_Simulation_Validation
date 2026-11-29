"""Summarize physical transfers after verifying complete, browser-playable sensor evidence."""
from math import hypot
from collections import Counter
import json
from pathlib import Path
from statistics import median
import sys

study = Path(__file__).resolve().parent
sys.path.insert(0, str(study.parent / "nov29-entry-progress"))
from station import proof

read = lambda p: json.loads(p.read_text())
families = {"back_door_finisher": "Back-door trim", "lh_upper_b_pillar": "B-pillar trim", "upper_hatch_finisher": "Upper hatch trim"}
outcomes = {
    "no_pinch": "Could not close on the part", "orientation_unobserved": "Could not confirm part orientation",
    "lift_unverified_by_camera": "Could not confirm lift", "load_observation_missing": "Lost sight of the load",
    "head_localization_lost": "Lost rack position", "head_localization_unavailable": "Could not locate rack",
    "imu_tilt_limit": "Robot tilted", "placement_unverified_by_camera": "Could not confirm placement",
    "timeout": "Time limit", "released_part_seen_in_requested_pocket": "Placed",
}
def summarize(arms):
    wins = [x for x in arms if x["completed"]]
    losses = [x for x in arms if not x["completed"]]
    elapsed = sum(x["elapsed_s"] for x in arms)
    wall = sum(x["active_wall_s"] for x in arms)
    return dict(attempts=len(arms), placed=len(wins), seated=sum(bool(x["score"]["accepted"]) for x in arms),
                drops=sum(x["drops"] for x in arms), interventions=sum(x["interventions"] for x in arms),
                started_carry=sum("carry" in x["phases"] for x in arms), started_insertion=sum("insert" in x["phases"] for x in arms),
                elapsed_s=round(elapsed,3), active_wall_s=round(wall,3), aggregate_real_time_factor=round(elapsed/wall,3), unaided_parts_per_active_sim_minute=round(60*len(wins)/elapsed,4),
                median_unaided_cycle_s=median(x["elapsed_s"] for x in wins) if wins else None,
                median_failed_time_s=median(x["elapsed_s"] for x in losses) if losses else None,
                stops=dict(Counter(x["stop"] for x in arms)), exposures=sum(x["head_rgb_count"] for x in arms),
                policy_p95_ms_range=[f(x["hardware"]["policy_update_ms"]["p95"] for x in arms) for f in (min,max)])
def visibility(scope,plan):
    layouts=[set(plan["existing_ids"]),set(read(scope/"selected.json")["kept_ids"])]
    out={}
    for group in ["design","heldout"]:
        by_source=read(scope/f"{group}-frames.json")
        counters=[]
        for ids in layouts:
            rows=[tags for samples in by_source.values() for _,tags in samples]
            seen=sum(not ids.isdisjoint(tags) for tags in rows)
            available=sum(bool(t) for t in rows)
            counters.append(dict(exposures=len(rows),seen=seen,any_sign_available=available,
                                 of_all=seen/len(rows),of_available=seen/available))
        out[group]=counters
    return out
def link(a):
    outcome="Placed" if a["completed"] else outcomes.get(a["stop"],a["stop"].replace("_"," ").capitalize())
    if a["drops"]:outcome+="; dropped"
    return f"[{outcome} · {a['elapsed_s']:.1f} s](http://100.122.29.80:8770/history?run={a['run']}&camera=policy-head)"
def seconds(s):
    return "—" if s is None else f"{s:.2f} s"
def write(scope, spread):
    plan=read(scope/"protocol.json")
    pairs=sorted([read(scope/"pair-scores"/f"{c['seed']}.json") for c in plan["cases"]],key=lambda x:x["destination"])
    labels=("D08 layout","Rack-wide layout") if spread else ("49 fixed signs","13 rack signs")
    groups={"All":pairs, **{v:[p for p in pairs if p["family"]==k] for k,v in families.items()},
            **{name:[p for p in pairs if start<=p["destination"]<start+5] for name,start in [("Top row",1),("Middle row",6),("Bottom row",11)]}}
    stats={k:{a:summarize([p[a] for p in group]) for a in ["control","candidate"]} for k,group in groups.items() if group}
    receipts={}
    for pair in pairs:
        for a in ("control","candidate"):
            arm=pair[a]; checked=proof(arm["run"])
            assert checked and checked["view_count"]==8 and not any(arm["training"].values())
            receipts[arm["run"]]=checked["recording_receipt"]
    whole=stats["All"]
    title="Where should the 13 rack signs go?" if spread else "Can the G1 service the full rack with 13 signs?"
    lines=["# "+title,"",f"With {labels[0].lower()}, the robot delivered {whole['control']['placed']} of {len(pairs)} parts unaided. With {labels[1].lower()}, it delivered {whole['candidate']['placed']} of {len(pairs)}.",
           "", ("Each layout uses seven signs on the source rack and six on the destination. A selection algorithm used the original head recordings from nine source cells. The six source cells evaluated here were held out of that selection. Historical trial outcomes were already available."
             if spread else "The 49-sign setup uses 22 signs per rack, four on the floor and one on the wall. The 13-sign setup keeps seven at the source and six at the destination. Those positions were chosen on two earlier trips to the middle B-pillar slot. This test uses the original 15-cell seed block, including the doors and hatches."),
           "", "| Setup | Placed unaided | Physically seated | Dropped | Needed help | Successful cycle, median | Time to failure, median | Unaided parts/min |","|---|---:|---:|---:|---:|---:|---:|---:|"]
    for lab,a in zip(labels,["control","candidate"]):
        v=whole[a]; n=len(pairs)
        lines.append(f"| {lab} | {v['placed']}/{n} | {v['seated']}/{n} | {v['drops']}/{n} | {v['interventions']}/{n} | {seconds(v['median_unaided_cycle_s'])} | {seconds(v['median_failed_time_s'])} | {v['unaided_parts_per_active_sim_minute']:.3f} |")
    lines+=["","Throughput includes the entire simulated time of every failed attempt. Operator recovery time between orders remains unmeasured. Each order started with 15 physical parts and requested one transfer.",
            "",f"| Subset | {labels[0]}, placed | {labels[1]}, placed |","|---|---:|---:|"]
    for k,arms in stats.items():
        if k!="All":lines.append(f"| {k} | {arms['control']['placed']}/{arms['control']['attempts']} | {arms['candidate']['placed']}/{arms['candidate']['attempts']} |")
    lines+=["","## How far the orders got","","| Setup | Started carrying | Started insertion | Physically seated | Confirmed and finished unaided |","|---|---:|---:|---:|---:|"]
    for lab,a in zip(labels,["control","candidate"]):
        z=whole[a];lines.append(f"| {lab} | {z['started_carry']}/{len(pairs)} | {z['started_insertion']}/{len(pairs)} | {z['seated']}/{len(pairs)} | {z['placed']}/{len(pairs)} |")
    extra={}
    if spread:
        extra["visibility"]=visibility(scope,plan)
        lines+=["","## What the camera could see","","We decoded the original, unchanged head recordings. The counts below ask whether any sign kept by each layout was visible. The physical transfer results above come from separately executed trials.","",
                f"| Frames | {labels[0]}, with a sign / all | {labels[1]}, with a sign / all | Frames showing any of the 44 available rack signs |","|---|---:|---:|---:|"]
        for k,(u,v) in extra["visibility"].items():
            lines.append(f"| {k.capitalize()} | {u['seen']}/{u['exposures']} ({u['of_all']:.1%}) | {v['seen']}/{v['exposures']} ({v['of_all']:.1%}) | {u['any_sign_available']} |")
    else:
        lines+=["","![Outcomes by destination shelf and sign layout](rack-outcomes.png)"]
        loads=read(scope/"load-at-stop.json")["groups"]
        assert all(g["scored"]==15 for g in loads.values())
        lines+=["","## Was the part still in the hand?","","For stops caused by an unconfirmed lift or a lost view of the load, we reconstructed contacts during the last 0.30 seconds after the run. A verified pinch required thumb and opposing finger contact, no outside support and less than 8 mm of motion relative to the hand.","","| Setup | Stops checked | Held clear of surroundings | Touching source | Touching floor | Other |","|---|---:|---:|---:|---:|---:|"]
        for k,g in loads.items():
            z=g["states"];n=g["stopped_for_load_check"]
            counts=[z.get(s,0) for s in ["held_between_fingers_clear_of_surroundings","touching_source_rack","touching_floor"]]
            lab=("49 signs" if k.startswith(plan["control"]+"/") else "13 signs")+(" + depth" if k.endswith("rgbd") else " · color only")
            lines.append("| "+lab+" | "+" | ".join(map(str,[n,*counts,n-sum(counts)]))+" |")
        lines+=["","[Per-run contact evidence and definitions](load-at-stop.json)"]
    lines+=["","## Recordings","","Select a result to open the original head camera. All eight views cover the same trajectory through placement or the stop.","",
            f"| Transfer | Part | Seed | {labels[0]} | {labels[1]} |","|---|---|---:|---|---|"]
    for p in pairs:lines.append(f"| S{p['source']:02d} → D{p['destination']:02d} | {families[p['family']]} | {p['seed']} | {link(p['control'])} | {link(p['candidate'])} |")
    sampled={}
    for label,poses in [("Robot",[p["control"]["initial_pose"]["robot"] for p in pairs]),("Requested part",[p["control"]["part_initial_pose"] for p in pairs])]:
        yaw=[float(x["yaw_deg"]) for x in poses]
        radius=[1000*hypot(*x["offset_xy_m"]) for x in poses]
        sampled[label]={"yaw_deg":[min(yaw),max(yaw)],"xy_offset_mm":[min(radius),max(radius)]}
    extra["starting_pose_ranges"]=sampled
    lines+=["","## Starting poses","","| Item | Sampled yaw | Distance from nominal starting position |","|---|---:|---:|"]
    for label,z in sampled.items():
        lines.append(f"| {label} | {z['yaw_deg'][0]:+.1f}° to {z['yaw_deg'][1]:+.1f}° | {z['xy_offset_mm'][0]:.1f}–{z['xy_offset_mm'][1]:.1f} mm |")
    if not spread:
        cues=read(scope/"finger-observer-holdout.json")
        lines+=["","## Could finger encoders have caught a lost part?","","We replayed a potential warning from the three existing finger encoders on 12 other starting poses. It flags 0.25 seconds of low finger deflection. We used simulated contacts after each run to check whether the hand was actually empty. The warning did not control the robot.","",
                "| Setup | Reached withdrawal | Observed empty hands | Empty hands the warning detected | First warnings with opposing finger contact throughout |","|---|---:|---:|---:|---:|"]
        for lab,a in zip(labels,["control","candidate"]):
            g=cues[a]; reached=sum(x['phase_reached'] for x in g['trials'])
            lines.append(f"| {lab} | {reached}/12 | {g['with_empty_window']} | {g['with_overlapping_alert']} | {g['counts'].get('finger_contact_throughout',0)} |")
        lines+=["","[Per-run encoder and contact evidence](finger-observer-holdout.json)"]
    url="tag-placement" if spread else "tag-count-all"
    lines+=["","## Equipment and scope","","The fixed signs were AprilTag 36h11 markers. One G1 head color camera supplied vision. The controller also received calibration, its work order, joint encoder readings and IMU data. The part fixtures retain three small raised colored markers, four dots and painted edges. The robot used no wrist camera, depth stream or part-mounted AprilTags. All paired runs started with identical physical states. Replaying the recorded sensors reproduced all motor commands exactly.",
            "","The code policy and SONIC ran with zero new human-video, teleoperation or simulation training episodes. The Intel i9-14900K ran policy inference and vision. The RTX 5090 ran MuJoCo Warp physics and rendered the camera views. Jetson performance remains unmeasured.",
            "","The rack and part dimensions are proxies. One start per cell measures the behavior on this test block. Nissan has yet to provide numeric acceptance targets. These results do not establish a minimum production sensor count or readiness to run on a physical robot.",
            "",f"[Open the comparison on the team station](http://100.122.29.80:8770/onboard?test={url}#rack-tests)"]
    lines+=["","### Simulator timing","","The real-time factor is simulated seconds divided by active wall-clock seconds. Rendering archived replays and waiting in the work queue are outside this interval. Concurrent station work can affect these timings.","","| Setup | Simulated time | Active wall time | Real-time factor |","|---|---:|---:|---:|"]
    for lab,a in zip(labels,["control","candidate"]):
        z=whole[a];lines.append(f"| {lab} | {z['elapsed_s']:.1f} s | {z['active_wall_s']:.1f} s | {z['aggregate_real_time_factor']:.2f}× |")
    shipment=study.parent/"nov29-face-sign-swap/nine/shipments/results.json"
    if not spread and shipment.is_file():
        followup=read(shipment)["candidate"]
        lines+=["","## Did the robot finish an uninterrupted shipment?","",
                f"On two mixed 15-part orders with nine rack signs and pickup-face dots, the G1 finished {followup['whole_orders_completed']}/{followup['orders']} whole orders. It attempted {followup['parts_attempted']} transfers and placed {followup['placed']} unaided. It dropped {followup['drops']}, requested help {followup['interventions']} times, and left {followup['unattempted']} parts unattempted.",
                "","Both stops occurred with a part still between the fingers. The original head image and the right-hand replay show the same instant from different viewpoints.",
                "","[Play the continuous orders](http://100.122.29.80:8770/onboard?test=nine-orders#rack-tests) · [See both camera angles](../nov29-face-sign-swap/nine/shipments/head-and-hand-at-stop.jpg) · [Compare the bottom-shelf withdrawal](http://100.122.29.80:8770/onboard?test=hatch-clearance#rack-tests)"]
    for path,data in [(scope/"README.md","\n".join(lines)+"\n"),(scope/"results.json",json.dumps(dict(metrics=stats,recording_receipts=receipts,**extra),indent=2)+"\n")]:
        tmp=path.with_suffix(".writing");tmp.write_text(data);tmp.replace(path)
    print(title,whole,flush=True)
if __name__=="__main__":
    for arg in sys.argv[1:] or ["rack","spread"]:
        write(study/"redistributed" if arg=="spread" else study,arg=="spread")
