"""Score hand/shelf and hand/part contact on the stored G1 trajectory after each run."""
from collections import Counter
import json
from pathlib import Path
import sys

import mujoco
import numpy as np

study=Path(__file__).resolve().parent


def score(folder):
    model=mujoco.MjModel.from_xml_path(str(folder/"scene.xml"))
    data=mujoco.MjData(model)
    names=[model.geom(i).name for i in range(model.ngeom)]
    bodies=[model.body(i).name for i in model.geom_bodyid]
    rates={}
    with np.load(folder/"trajectory.npz",allow_pickle=False) as trace:
        clock, phases, poses=[trace[k] for k in ("time","phase","qpos")]
        for phase in ("enter","reach","close","lift","extract","carry","insert","open"):
            chosen=np.flatnonzero(phases==phase)[::5]
            counts=Counter()
            first={}
            for index in chosen:
                data.qpos[:]=poses[index]
                mujoco.mj_forward(model,data)
                active=set()
                touched_digits=set()
                for contact in data.contact:
                    if contact.dist>.0005:continue
                    a,b=map(int,contact.geom)
                    for hand,other in ((a,b),(b,a)):
                        limb=bodies[hand]
                        if not limb.startswith(("right_wrist","right_hand")):continue
                        if names[other].startswith("source_cell"):
                            active.add("hand_source_rack")
                        if names[other].startswith("target_cell"):
                            active.add("hand_destination_rack")
                        if bodies[other]=="part_08":
                            active.add("hand_requested_part")
                            if "_thumb_" in limb:touched_digits.add("thumb")
                            if "_middle_" in limb or "_index_" in limb:touched_digits.add("opposing")
                if len(touched_digits)==2:active.add("thumb_and_opposing_finger")
                counts.update(active)
                for k in active:first.setdefault(k,round(float(clock[index]),3))
            rates[phase]={"sampled_frames":len(chosen),"contacts":dict(counts),"first_s":first}
    return {"run":folder.name,"phases":rates}


if __name__=="__main__":
    runs=Path(sys.argv[1])
    proto=json.loads((study/"protocol.json").read_text())
    cases=proto["cases"]+json.loads((study/"prospective.json").read_text())["cases"]
    output=[]
    for case in cases:
        for key in ("control","candidate"):
            output.append(score(runs/f"{proto[key]}-{case['seed']}-head-rgb-s08"))
    (study/"contacts.json").write_text(json.dumps({"sampling":"Every fifth recorded 50 Hz control frame in each named phase, reconstructed contacts within 0.5 mm. For scoring only.","runs":output},indent=2)+"\n")
