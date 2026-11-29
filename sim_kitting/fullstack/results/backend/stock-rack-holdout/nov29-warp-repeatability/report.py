"""Quantify cold-start repeatability. These motor-input replays do not count as transfers."""
from pathlib import Path
import json
import numpy as np

study=Path(__file__).resolve().parent
read=lambda p:json.loads(p.read_text())
rows=[]
for mode,title in (("default","Factory physics as deployed"),("all","All reproducibility flags"),("all-awake","All flags, awake stock, one solver island")):
    labels=[f"{mode}-{i}" for i in (1,2)]
    a,b=[read(study/(k+".json")) for k in labels]
    assert a["mode"]==b["mode"] and a["initial"]==b["initial"] and a["inputs"]==b["inputs"]
    assert a["ticks"]==b["ticks"]==250 and a["steps"]==b["steps"]==1250
    assert a["contact_ticks"]==b["contact_ticks"]==250 and a["overflow"]==b["overflow"]==0
    assert a["mode"]==(0 if mode=="default" else 7)
    if mode=="all-awake":assert not any(e["sleep"] or e["islands"] for e in (a,b))
    fields={}
    with np.load(study/(labels[0]+".npz")) as x,np.load(study/(labels[1]+".npz")) as y:
        for k in ("qpos","qvel","ctrl"):
            A,B=x[k],y[k]
            assert A.shape==B.shape and A.shape[0]==251 and np.array_equal(A[0],B[0])
            d=np.abs(A-B)
            different=np.flatnonzero((d>0).any(axis=1))
            fields[k]=dict(bitwise=a['traces'][k]==b['traces'][k],first_different_tick=int(different[0]) if len(different) else None,
                           first_control_frame_max=float(d[1].max()),peak_absolute_component=float(d.max()))
            assert fields[k]['bitwise']==(not len(different))
    rows.append(dict(mode=mode,title=title,ticks=250,step_wall_s=[a["step_wall_s"],b["step_wall_s"]],
                     initial_hashes=a["initial"],motor_inputs=a["inputs"],fields=fields,
                     contacts=[a["max_contacts"],b["max_contacts"]],constraints=[a["max_constraints"],b["max_constraints"]],
                     overflow=[a["overflow"],b["overflow"]]))
assert all(r["motor_inputs"]==rows[0]["motor_inputs"] and r["initial_hashes"]==rows[0]["initial_hashes"] for r in rows)
(study/"results.json").write_text(json.dumps(rows,indent=2)+"\n")
lines=["# Does the G1 follow the same motion when we repeat the same inputs?","",
"Each pair started from identical positions, velocities and motor controls on the same RTX 5090. We replayed five seconds of the original 15-part order’s recorded joint targets and gains through the same torque controller. The G1 and every loose part remained in physical contact simulation. This measures numerical repeatability before comparing sensors or motion code.","",
"| Physics setting | Position trace reproduced exactly | First differing position frame | Wall seconds to advance 5 simulated seconds, runs 1 and 2 |",
"|---|---|---:|---:|"]
for r in rows:
    q=r["fields"]["qpos"];dt=q["first_different_tick"]
    lines.append(f"| {r['title']} | {'Yes' if q['bitwise'] else 'No'} | {('—' if dt is None else f'{dt*.02:.2f} s')} | {r['step_wall_s'][0]:.2f}, {r['step_wall_s'][1]:.2f} |")
lines+=["","All six runs had contacts at all 250 control frames. The solver reported zero contact or constraint overflows. The station runs MuJoCo Warp 4.0.1 and Warp 1.19.0. Timing includes stepping the GPU with other station work present. It excludes setup and camera rendering.","",
"MuJoCo Warp documents optional reproducibility flags. This test exercises the station’s split-step torque controller and CUDA graph. The results apply to those specific physics paths, versions, and initial conditions. No run in this diagnostic counted toward Nissan’s transfer KPIs. [MuJoCo Warp determinism](https://mujoco.readthedocs.io/en/latest/mjwarp/#determinism)","",
"[Protocol](protocol.json) · [Awake-stock comparison](awake-protocol.json) · [Motion measurements and input hashes](results.json)"]
if not all(v["bitwise"] for v in rows[1]["fields"].values()):
    lines+=["","The predeclared full D08 comparison using the all-flags factory solver did not run because the independent repeatability check failed. The original scene, controller, and live station defaults remain in use."]
(study/"README.md").write_text("\n".join(lines)+"\n")
