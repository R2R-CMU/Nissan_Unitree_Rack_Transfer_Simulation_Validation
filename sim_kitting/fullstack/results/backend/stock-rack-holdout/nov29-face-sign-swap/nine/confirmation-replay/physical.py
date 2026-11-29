"""Post-run support/placement scoring. The shadow estimator never imports this module."""
import math
import json
import sys
from pathlib import Path
import numpy as np
import mujoco
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz

f,dst=map(Path,sys.argv[1:]); decision=json.loads(dst.read_text())
t=decision["first"]["time"]
s=json.loads((f/"summary.json").read_text());order=s["orders"][0]
model=mujoco.MjModel.from_xml_path(str(f/"scene.xml"));data=mujoco.MjData(model)
body=model.body(order["unit"]).id
goal,desired=target_point(model,body,order["target"],order["family"])
hand=np.array([model.body(b).name.startswith(("right_hand_","left_hand_")) or model.body(b).name.endswith("wrist_yaw_link") for b in model.geom_bodyid])
prefix=f"target_cell{order['target']+1:02d}"
supports=np.array([model.geom(g).name.startswith((prefix+"_saddle",prefix+"_dunnage",prefix+"_shelf")) for g in range(model.ngeom)])
j=model.joint(order["unit"]+"_free").dofadr.item()
rows=[]
with np.load(f/"trajectory.npz") as tr:
    start=max(0,int(np.searchsorted(tr["time"],t,side="right"))-1)
    assert t-tr["time"][start]<.06
    for i in range(start,len(tr["time"])):
        data.qpos[:]=tr["qpos"][i];mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data);mujoco.mj_collision(model,data)
        cs=data.contact;pairs=cs.geom[:data.ncon];side=model.geom_bodyid[pairs]==body
        chosen=(side[:,0]|side[:,1])&(cs.dist[:data.ncon]<=.0005)
        other=np.where(side[chosen,0],pairs[chosen,1],pairs[chosen,0]);normals=cs.frame[:data.ncon,2][chosen]
        support=bool(np.any(supports[other]&(np.where(side[chosen,0],-normals,normals)>.17)))
        free=not hand[other].any();R=data.xmat[body].reshape(3,3);err=float(np.linalg.norm(data.xpos[body]-goal))
        angle=float(np.degrees(np.arccos(np.clip((np.trace(desired.T@R)-1)/2,-1,1))))
        tilt=abs(math.degrees(math.asin(np.clip((rz(-YAW["target"])@R)[2,2],-1,1))))
        u=float(np.linalg.norm(tr["qvel"][i,j:j+3]));w=float(np.linalg.norm(tr["qvel"][i,j+3:j+6]))
        seated=bool(support and free and err<.05 and angle<=20 and tilt<=15 and u<.025 and w<.15)
        rows.append(dict(t=float(tr["time"][i]),supported=support,hand_clear=bool(free),mm=err*1000,angle=angle,tilt=tilt,linear_mps=u,angular_rps=w,seated=seated))
score=json.loads((f/"onboard-score.json").read_text())
summary=dict(run=f.name,policy_confirmation_time=t,first_physics_timestamp=rows[0]["t"],remaining_trace_s=rows[-1]["t"]-t,
 terminal_accepted=bool(score["accepted"]),drop=bool(score["drops"]),all_samples_seated=all(r["seated"] for r in rows),
 all_samples_supported=all(r["supported"] for r in rows),all_samples_clear=all(r["hand_clear"] for r in rows),recorded_samples=len(rows),
 first=rows[0],last=rows[-1],exceptions=[r for r in rows if not r["seated"]])
(dst.parent.parent/"physical"/dst.name).write_text(json.dumps(summary,indent=2)+"\n")
