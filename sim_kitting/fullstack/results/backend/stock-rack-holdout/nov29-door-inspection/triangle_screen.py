"""Check the actual detector on the last 1.2 s of every door-trim carry from the paired stock runs."""
import json
import sys
from pathlib import Path
from types import SimpleNamespace
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts()
root=Path(sys.argv[1]); study=Path(__file__).resolve().parent
def evaluate(folder):
    m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml')); d=mujoco.MjData(m)
    check=SimpleNamespace(data=d,part_type='back_door_finisher',fing_a=[],qadr=m.jnt_qposadr[m.actuator_trnid[:,0]],
                          events=[],pose_anchor=None)
    # The detector is evaluated against the scene only after it has emitted a pose.
    plant=mujoco.MjModel.from_xml_path(str(folder/'scene.xml')); truth=mujoco.MjData(plant)
    src=int(folder.name.split('-s')[-1]);part=plant.body(f'part_{src:02d}').id
    recorded=json.loads((folder/'sensors/exposures.json').read_text());frame_by_t={r['t']:r for r in recorded}
    rows=[]
    with np.load(folder/'trajectory.npz') as trace, np.load(folder/'robot-bus.npz') as bus:
        time=bus['time'];selected=(bus['phase']=='carry')&(bus['head']>=0)
        if selected.any(): selected &= time>=time[selected][-1]-1.2
        for i in np.flatnonzero(selected):
            stamp=float(bus['head'][i]); assert abs(trace['time'][i]-time[i])<1e-5
            check.clock=float(time[i]);d.qpos[check.qadr]=bus['position'][i]
            mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_camlight(m,d)
            frame=camera_frame(folder/'sensors',frame_by_t[stamp]);check.camera_frames={'head':frame}
            pose=InspectionPolicy._painted_door_pose(check)
            truth.qpos[:]=trace['qpos'][i]
            mujoco.mj_kinematics(plant,truth);mujoco.mj_comPos(plant,truth);mujoco.mj_camlight(plant,truth)
            near=np.linalg.norm(truth.xpos[part]-truth.site('grasp_center').xpos)
            record=dict(t=round(stamp,3),target_distance_from_hand_mm=round(float(near*1000),1),fix=pose is not None)
            if pose is not None:
                c=d.cam('g1_head_rgb');r=c.xmat.reshape(3,3)
                ctrue=truth.cam('g1_head_rgb');rr=ctrue.xmat.reshape(3,3)
                xyz=ctrue.xpos+rr@r.T@(pose[0]-c.xpos);rot=rr@r.T@pose[1]
                record['center_error_mm']=round(float(np.linalg.norm(xyz-truth.xpos[part])*1000),3)
                record['angle_error_deg']=round(float(np.rad2deg(np.arccos(np.clip((np.trace(rot.T@truth.xmat[part].reshape(3,3))-1)/2,-1,1)))),3)
            rows.append(record)
    return rows
result={}
for layout in ('stock-tags94-ba','stock-noparttag-bb'):
    for src,seed in [(1,351510092),(4,2528961609),(7,2338871477),(10,2826597556),(13,4086911384)]:
        f=root/f'{layout}-{seed}-head-rgbd-s{src:02d}'
        r=evaluate(f);result[f.name]=r
        print(f.name,len(r),sum(x['fix'] for x in r),flush=True)
(study/'triangle-screen.json').write_text(json.dumps(result,indent=2)+'\n')
