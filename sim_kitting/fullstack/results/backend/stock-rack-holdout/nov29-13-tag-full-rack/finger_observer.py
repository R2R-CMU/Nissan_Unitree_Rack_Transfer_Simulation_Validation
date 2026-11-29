"""Blindly apply the hatch-derived hand signal to 12 other source cells. All physical labels are post-run."""
import json
from pathlib import Path
import sys
from collections import Counter
import mujoco
import numpy as np

study=Path(__file__).resolve().parent
read=lambda path:json.loads(path.read_text())
runs=Path.home()/".local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard"
joints=["thumb_1","index_0","middle_0"]

def finished_windows(active, condition, t):
    left=None
    windows=[]
    for j,(on,low) in enumerate(zip(active,condition)):
        if on and low:
            if left is None:left=j
            if t[j]-t[left]>=.249: windows.append((left,j))
        else:left=None
    return windows

def measure(f):
    score=read(f/"onboard-score.json")
    order=score["by_order"][0]
    assert read(f/"sensor-replay.json")["max_command_delta"]==0
    calibration=mujoco.MjModel.from_xml_path(str(f/"robot-calibration.xml"))
    axes=[calibration.actuator(f"right_hand_{name}_joint").id for name in joints]
    with np.load(f/"robot-bus.npz") as bus:
        t,phase,pos,cmd=[bus[k] for k in ("time","phase","position","command")]
    active=np.isin(phase,["extract","inspect_load"])
    lag=(cmd[:,axes]-pos[:,axes])*np.array([-1.,1.,1.])
    loaded=(lag[:,0]>.032)&(lag[:,1:].max(axis=1)>.032)
    alerts=finished_windows(active,~loaded,t)
    predicted=alerts[0][1] if alerts else None
    result=dict(run=f.name,source=order["source"],phase_reached=bool(active.any()),
        first_alert_s=round(float(t[predicted]),3) if predicted is not None else None)
    if not active.any():return dict(**result,outcome="phase_not_reached",any_empty_window=False)
    model=mujoco.MjModel.from_xml_path(str(f/"scene.xml")); data=mujoco.MjData(model)
    part=model.body(f"part_{order['source']:02d}").id
    bodies=[model.body(b).name for b in model.geom_bodyid]
    with np.load(f/"trajectory.npz") as traj: times,qpos=traj["time"],traj["qpos"]
    # Match timestamps exactly; do not use the nearest state after the observation.
    indices=np.searchsorted(times,t)
    for i in np.flatnonzero(active):
        near=int(np.argmin(abs(times[max(0,indices[i]-1):min(len(times),indices[i]+1)]-t[i])))+max(0,indices[i]-1)
        assert abs(times[near]-t[i])<.003,(f.name,t[i],times[near])
        indices[i]=near
    touch=np.zeros(len(t),bool); opposed=touch.copy()
    for i in np.flatnonzero(active):
        data.qpos[:]=qpos[indices[i]]
        mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data);mujoco.mj_collision(model,data)
        digits=set()
        for c in data.contact:
            if c.dist>.0005:continue
            a,b=map(int,c.geom)
            if model.geom_bodyid[a]!=part:a,b=b,a
            if model.geom_bodyid[a]!=part:continue
            name=bodies[b]
            if name.startswith(("right_hand","right_wrist")):
                touch[i]=True
                if "thumb" in name:digits.add("thumb")
                if any(d in name for d in ("index","middle")):digits.add("other")
        opposed[i]=len(digits)==2
    empty=finished_windows(active,~touch,t)
    if predicted is None: outcome="no_alert"
    else:
        left=alerts[0][0]; window=slice(left,predicted+1)
        outcome="empty_hand" if not touch[window].any() else "finger_contact_throughout" if opposed[window].all() else "ambiguous"
    return dict(**result,outcome=outcome,any_empty_window=bool(empty),
                first_empty_window_s=round(float(t[empty[0][1]]),3) if empty else None,
                any_alert_during_confirmed_empty=bool({b for _,b in alerts}&{b for _,b in empty}))
def main():
    plan=read(study/"protocol.json")
    cases=[c for c in plan["cases"] if c["source"] not in (3,9,12)]
    assert len(cases)==12
    results={}
    for arm in ["control","candidate"]:
        data=[measure(runs/f"{plan[arm]}-{c['seed']}-head-rgb-s{c['source']:02d}") for c in cases]
        reachable=[r for r in data if r["phase_reached"]]
        results[arm]=dict(trials=data,counts=dict(Counter(r["outcome"] for r in data)),
                          with_empty_window=sum(r["any_empty_window"] for r in reachable),
                          with_overlapping_alert=sum(r["any_alert_during_confirmed_empty"] for r in reachable))
    out=study/"finger-observer-holdout.json"; tmp=out.with_suffix(".writing")
    tmp.write_text(json.dumps(results,indent=2)+"\n");tmp.replace(out)
    print({k:{i:j for i,j in g.items() if i!="trials"} for k,g in results.items()},flush=True)
if __name__=="__main__":main()
