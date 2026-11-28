"""Replay a recorded free-body run through both surveys, comparing actual RGB fixes."""
import argparse
import json
from pathlib import Path
import mujoco
import numpy as np
from .blender_model import recorded_model
from .compact_job import CompactJob
from .navigation import CORNERS,DockNavigator,detect_pose

def replay(model,trace):
    d=mujoco.MjData(model);mujoco.mj_forward(model,d)
    n=DockNavigator(model,d)
    table={}
    for g in range(model.ngeom):
        name=model.geom(g).name
        if not name.startswith('dock_tag_') or not name[9:].isdigit():continue
        tag=int(name[9:])
        axes=d.geom_xmat[g].reshape(3,3)
        # Optical TL TR BR BL are measured along the textured plane's X and Y axes.
        half=.5*(.16 if tag==30 else .08)
        corners=np.array([[-1,1,0],[1,1,0],[1,-1,0],[-1,-1,0]])*half
        table[tag]=d.geom_xpos[g]+corners@axes.T
    times=[];misses={};errors=[];phases={};gap=0.;last=0.;sample=-1.
    try:
        for i,t in enumerate(trace['time']):
            if t-sample<.14-1e-6:continue
            sample=t;phase=str(trace['phase'][i]);q=trace['qpos'][i]
            d.qpos[:]=q;mujoco.mj_forward(model,d);n.renderer.update_scene(d,camera='dock_rgb',scene_option=n.scene_options)
            imu=np.empty(9);mujoco.mju_quat2Mat(imu,d.sensor('nav_attitude').data)
            seen,_=detect_pose(n.renderer.render(),n.detector,imu.reshape(3,3),table)
            phases[phase]=phases.get(phase,0)+1
            if seen is None:
                misses[phase]=misses.get(phase,0)+1;gap=max(gap,float(t-last))
            else:
                errors.append(float(np.linalg.norm(seen[:2]-q[:2])));last=t
            times.append(float(t))
    finally:n.close()
    return dict(frames=len(times),valid_fixes=len(errors),longest_loss_s=round(gap,3),p95_xy_error_mm=round(float(np.percentile(errors,95))*1000,1) if errors else None,frames_by_phase=phases,misses_by_phase=misses)

def main():
    p=argparse.ArgumentParser();p.add_argument('recording',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
    first=recorded_model(a.recording/'scene.xml')
    job=CompactJob(count=1);job.nav.close()
    import hashlib
    with np.load(a.recording/'trajectory.npz') as tr:
        result={'trajectory_sha256':hashlib.sha256((a.recording/'trajectory.npz').read_bytes()).hexdigest(),
                'recorded_survey':replay(first,tr),'current_survey':replay(job.model,tr)}
    a.output.parent.mkdir(exist_ok=True,parents=True)
    a.output.write_text(json.dumps(result,indent=2)+'\n')
    print({k:(r['valid_fixes'],r['frames'],r['longest_loss_s']) for k,r in result.items() if isinstance(r,dict)})
if __name__=='__main__':main()
