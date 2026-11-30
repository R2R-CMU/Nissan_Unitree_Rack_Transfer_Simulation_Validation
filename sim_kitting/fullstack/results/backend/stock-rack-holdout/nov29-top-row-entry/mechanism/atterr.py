"""Diagnostic only: replay the controller on CPU, capture each in-hand part pose it measures, and compare with the plant truth
(part pose relative to the grasp site) at the same tick. Truth is never fed to the controller."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack import onboard_replay as R
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_whole_body import enable_whole_body_reach
np.set_printoptions(precision=3,suppress=True)
def ang(A,B): return math.degrees(math.acos(np.clip((np.trace(A.T@B)-1)/2,-1,1)))
for folder in map(Path,sys.argv[1:]):
    register_nissan_parts(); recipe=json.loads((folder/'work-order.json').read_text())
    model=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
    p=InspectionPolicy(model,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models',recipe['profile'])
    if recipe['options'].get('low_top_entry'):
        from sim_kitting.fullstack.onboard_top_entry import enable_low_top_entry; enable_low_top_entry(p)
    reach=enable_whole_body_reach(p)
    from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection; enable_top_inspection(p)
    from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
    from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
    enable_hatch_withdrawal(p,enable_source_pinch(p))
    from sim_kitting.fullstack.onboard_gaze import enable_held_load_gaze; enable_held_load_gaze(p)
    reach.watch_output()
    plant=mujoco.MjModel.from_xml_path(str(folder/'scene.xml')); pd=mujoco.MjData(plant); tr=np.load(folder/'trajectory.npz')
    unit=str(tr['active_part'][0]); body=plant.body(unit).id; ptool=plant.site('grasp_center').id
    image_dir=folder/'sensors'; exposures={(r['camera'],r['t']):r for r in json.loads((image_dir/'exposures.json').read_text())}
    bus=dict(np.load(folder/'robot-bus.npz')); seen=[None]
    inner=p._view
    def view(around,prior):
        out=inner(around,prior); seen[0]=(out,p.vision.last_part_method) if out is not None else None; return out
    p._view=view
    s=json.loads((folder/'onboard-score.json').read_text())['by_order'][0]
    print('==',folder.name[6:],s['family'],'D%02d'%s['destination'],'seated',s['accepted'])
    n=0
    for i,t in enumerate(bus['time']):
        frames={k:R.camera_frame(image_dir,exposures[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0}
        seen[0]=None; ph0=p.phase
        p.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
        if p.phase in ('preinsert','insert','lower','open') and i%20==0:
            from sim_kitting.fullstack.onboard_state import rotation as _rot
            Re=_rot(p.odometry.quat); q=tr['qpos'][i][3:7]; Rt=np.empty(9); mujoco.mju_quat2Mat(Rt,q); Rt=Rt.reshape(3,3); dR=Rt.T@Re
            tilt=np.degrees([np.arctan2(dR[2,1],dR[2,2]),-np.arcsin(np.clip(dR[2,0],-1,1)),np.arctan2(dR[1,0],dR[0,0])]); tp=np.degrees(-np.arcsin(np.clip(Rt[2,0],-1,1))); gy=np.degrees(np.linalg.norm(bus['gyro'][i]))
            print(f'  {t:6.2f} {p.phase:9s} attitude estimate error roll/pitch/yaw deg {np.round(tilt,1)} | true pelvis pitch {tp:5.1f} deg | gyro {gy:5.1f} deg/s | accel {np.round(bus["acceleration"][i],1)}')
        if p.phase in ('insert','lower') and i%40==0:
            e=p.odometry.pos-tr['qpos'][i][:3]; pd.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(plant,pd); te=p.data.site('grasp_center').xpos-pd.site_xpos[ptool]; th=p._in_native(p.target_hand)-pd.site_xpos[ptool]
            print(f'  {t:6.2f} {p.phase:7s} base estimate error (world x,y,z) mm {np.round(1000*e)} | believed-minus-true hand mm {np.round(1000*te)} | commanded-minus-true hand mm {np.round(1000*th)} | short {reach.short} held {reach.held}')
        if False:
            (pos,rot),method=seen[0]; tool=p.data.site('grasp_center'); Rt=tool.xmat.reshape(3,3)
            est_off=Rt.T@(pos-tool.xpos); est_R=Rt.T@rot
            pd.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(plant,pd); Tt=pd.site_xmat[ptool].reshape(3,3)
            true_off=Tt.T@(pd.xpos[body]-pd.site_xpos[ptool]); true_R=Tt.T@pd.xmat[body].reshape(3,3)
            n+=1
            if n<=3 or ph0!='carry' or n%10==0: print(f'  {t:6.2f} {ph0:14s} {method:16s} est offset in hand mm {np.round(1000*est_off)} true {np.round(1000*true_off)} | position error {1000*np.linalg.norm(est_off-true_off):5.1f} mm | orientation error {ang(est_R,true_R):5.1f} deg')
    a=getattr(p,'pose_anchor',None)
