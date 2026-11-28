"""Replay moving E-stop trials and identify the joint/body still moving after 0.5 s."""
from pathlib import Path
import json
import sys
import numpy as np
import mujoco as mj
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent.parent))
from sim_kitting.kitting_sim import KittingSim


def study(directory):
    reference=json.loads((directory/"control.json").read_text())
    data=[]
    for r in reference["trials"]:
        if r["command"]!="estop":continue
        s=KittingSim(seed=r["seed"],part_type=r["part_type"],source_slot=r["number"]%3,
                     target_slot=(2*r["number"])%3,workcell=reference["workcell"])
        try:
            s.command("start")
            while s.data.time < r["t_command_s"]-1e-7 and s.status=="running":
                s.step(.04)
            if s.status!="running":
                data.append({"number":r["number"],"replay_setup_failure":s.status})
                continue
            s.command("estop")
            s.step(.5)
            metrics=[]
            for j in range(s.model.njnt):
                index=s.model.jnt_dofadr[j]
                name=s.model.joint(j).name
                kind=s.model.jnt_type[j]
                if kind==mj.mjtJoint.mjJNT_FREE:
                    metrics.extend([(name+".linear",float(np.linalg.norm(s.data.qvel[index:index+3])),"m/s",.001),
                                    (name+".angular",float(np.linalg.norm(s.data.qvel[index+3:index+6])),"rad/s",.01)])
                else:
                    linear=kind==mj.mjtJoint.mjJNT_SLIDE
                    metrics.append((name,abs(float(s.data.qvel[index])),"m/s" if linear else "rad/s",.001 if linear else .01))
            above=[(name,v,unit) for name,v,unit,lim in metrics if v>lim]
            data.append({"number":r["number"],"seed":r["seed"],"phase":r["phase_before"],
                         "whole_scene_held_stop":r["stopped_in_0_5s"],"over_tolerance_at_0_5s":above,
                         "robot_below_tolerance_at_0_5s":all(n.startswith("part_free") for n,_,_ in above)})
        finally:s.close()
    out={"workcell":reference["workcell"],"comparison":"A single sample at 0.5 s identifies remaining motion. The formal sustained-rest test is in control.json.","trials":data}
    (directory/"brake-diagnostics.json").write_text(json.dumps(out,indent=2)+"\n")
    print(out["workcell"],[(r["phase"],r["over_tolerance_at_0_5s"]) for r in data if r.get("whole_scene_held_stop") is False])


if __name__=="__main__":
    study(HERE/"results")
    study(HERE/"results/open_tote")
