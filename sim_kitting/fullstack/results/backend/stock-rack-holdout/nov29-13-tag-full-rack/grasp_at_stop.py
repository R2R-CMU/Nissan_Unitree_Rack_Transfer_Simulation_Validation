"""Inspect the last 0.30 s of a requested part's motion after a visual load check stopped a run."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys

import mujoco
import numpy as np

study = Path(__file__).resolve().parent
read = lambda path: json.loads(path.read_text())
runs = Path.home() / ".local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard"
failure_types = {"load_observation_missing","lift_unverified_by_camera"}


def inspect(folder):
    s = read(folder / "onboard-score.json")
    assert s["stop"] in failure_types and s["attempted"] >= 1
    assert s["provenance"]["audit_passed"]
    replay = read(folder / "sensor-replay.json")
    assert replay["passed"] and replay["max_command_delta"] == 0
    order = [r for r in s["by_order"] if r["attempted"]][-1]
    model = mujoco.MjModel.from_xml_path(str(folder / "scene.xml"))
    data = mujoco.MjData(model)
    unit = model.body(f"part_{order['source']:02d}").id
    wrist = model.site("grasp_center").id
    geom_names = [model.geom(i).name for i in range(model.ngeom)]
    bodies = [model.body(b).name for b in model.geom_bodyid]
    states = []
    relative = []
    with np.load(folder/"trajectory.npz", allow_pickle=False) as trace:
        t=trace["time"]
        indices=np.flatnonzero(t >= t[-1]-.300001)
        assert len(indices)>=15 and abs(t[-1]-s["sim_seconds"])<.03
        for i in indices:
            data.qpos[:]=trace["qpos"][i]
            mujoco.mj_forward(model,data)
            # Report displacement relative to the moving hand, independently of the whole-body walk.
            hand_rot=data.site_xmat[wrist].reshape(3,3)
            relative.append(hand_rot.T@(data.xpos[unit]-data.site_xpos[wrist]))
            flags=set()
            for c in data.contact:
                if c.dist>.0005:continue
                a,b=map(int,c.geom)
                if (model.geom_bodyid[a]==unit)==(model.geom_bodyid[b]==unit):continue
                other=b if model.geom_bodyid[a]==unit else a
                body,name=bodies[other],geom_names[other]
                if body.startswith("right_hand"):
                    flags.add("hand")
                    if "_thumb_" in body:flags.add("thumb")
                    if "_middle_" in body or "_index_" in body:flags.add("opposing_finger")
                elif body.startswith("right_wrist"):
                    flags.add("hand")
                else:
                    flags.add("other_contact")
                    if name=="floor":flags.add("floor")
                    if name.startswith("source_"):flags.add("source_rack")
                    if name.startswith("target_"):flags.add("destination_rack")
            if {"thumb","opposing_finger"} <= flags:flags.add("opposed")
            states.append(flags)
    frames=len(states)
    counts=Counter(k for state in states for k in state)
    pts=np.array(relative)
    span_mm=1000*float(np.linalg.norm(pts[:,None]-pts[None,:],axis=2).max())
    if counts["opposed"]>=.9*frames and counts["other_contact"]==0 and span_mm<=8:
        condition="held_between_fingers_clear_of_surroundings"
    elif "floor" in states[-1]:
        condition="touching_floor"
    elif "source_rack" in states[-1]:
        condition="touching_source_rack"
    elif "destination_rack" in states[-1]:
        condition="touching_destination_rack"
    elif "hand" not in states[-1]:
        condition="clear_of_hand"
    else:
        condition="hand_contact_without_verified_stable_pinch"
    return dict(run=folder.name,source=order["source"],destination=order["destination"],family=order["family"],
                stop=s["stop"],elapsed_s=s["sim_seconds"],drop=bool(order["drop"]),independent_terminal_state=condition,
                terminal_contacts=sorted(states[-1]),contact_frames=dict(counts),samples=frames,
                window_start_s=round(float(t[indices[0]]),3),window_end_s=round(float(t[-1]),3),
                relative_position_span_mm=round(span_mm,2),trajectory_sha256=s["provenance"]["trajectory_sha256"],
                head_camera=f"http://100.122.29.80:8770/history?run={folder.name}&camera=policy-head")


if __name__=="__main__":
    plan=read(study/"protocol.json")
    methods="Contact geometry was reconstructed only after the robot stopped. Across the final 0.30 s, contacts within 0.5 mm count. A stable pinch requires thumb and opposing finger contact in 90% of frames, no other external contact in any frame, and at most 8 mm relative part motion in the hand frame. This describes the observed interval, not grasp force or future retention. A scored drop can precede later contact."
    groups={}
    for profile,cohort in (("head-rgbd",plan["control"]),("head-rgb",plan["control"]),("head-rgb",plan["candidate"])):
        rows=[]
        audited=0
        for case in plan["cases"]:
            f=runs/f"{cohort}-{case['seed']}-{profile}-s{case['source']:02d}"
            if not (f/"sensor-replay.json").is_file():continue
            audited+=1
            if read(f/"onboard-score.json")["stop"] in failure_types:rows.append(inspect(f))
        groups[cohort+"/"+profile]=dict(scored=audited,stopped_for_load_check=len(rows),states=dict(Counter(x["independent_terminal_state"] for x in rows)),drops=sum(x["drop"] for x in rows),trials=rows)
    output=study/"load-at-stop.json"
    temp=output.with_suffix(".writing")
    temp.write_text(json.dumps(dict(method=methods,groups=groups),indent=2)+"\n")
    temp.replace(output)
    print({k:(v['scored'],v['stopped_for_load_check'],v['states']) for k,v in groups.items()})
