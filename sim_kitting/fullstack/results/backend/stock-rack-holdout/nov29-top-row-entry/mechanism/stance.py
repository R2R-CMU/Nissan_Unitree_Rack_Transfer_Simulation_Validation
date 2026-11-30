"""Offline: replay a whole-body cohort run, log reach requests in `insert`, and test base offsets that would make them reachable."""
import sys,json
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack import onboard_replay as R
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_whole_body import enable_whole_body_reach, POSTURES
folder=Path(sys.argv[1]); phases=sys.argv[2].split(',')
register_nissan_parts(); recipe=json.loads((folder/'work-order.json').read_text())
model=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
p=InspectionPolicy(model,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models',recipe['profile'])
reach=enable_whole_body_reach(p); inner=reach.ik; log=[]
def ik(xyz,yaw,seed=None):
    q=inner(xyz,yaw,seed)
    if p.phase in phases: log.append((p.clock,p.phase,np.array(xyz,float),np.array(yaw,float),p.data.qpos.copy(),reach.look.copy(),np.r_[p.targetq[reach.waist_a],q]))
    return q
p._ik=ik
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
enable_top_inspection(p)
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
enable_hatch_withdrawal(p,enable_source_pinch(p))
if recipe['options'].get('held_load_gaze'):
    from sim_kitting.fullstack.onboard_gaze import enable_held_load_gaze; enable_held_load_gaze(p)
reach.watch_output()
image_dir=folder/'sensors'; exposures={(r['camera'],r['t']):r for r in json.loads((image_dir/'exposures.json').read_text())}
bus=dict(np.load(folder/'robot-bus.npz'))
for i,t in enumerate(bus['time']):
    frames={k:R.camera_frame(image_dir,exposures[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0}
    cmd=p.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
    assert np.max(np.abs(cmd-bus['command'][i]))<1e-7,t
print(len(log),'requests in',phases)
pel=model.body('pelvis').id
for name,sel in (('first',log[len(log)//10]),('mid',log[len(log)//2]),('last',log[-1])):
    t,ph,xyz,Rm,qpos,look,qsol=sel
    p.data.qpos[:]=qpos; mujoco.mj_kinematics(model,p.data)
    Rp=p.data.xmat[pel].reshape(3,3); fwd=Rp[:,0]*[1,1,0]; fwd/=np.linalg.norm(fwd); left=np.array([-fwd[1],fwd[0],0])
    rel=Rp.T@(xyz-p.data.xpos[pel]); reach.look=look
    print(f'-- {name} t={t:.2f} {ph} target in pelvis frame fwd/left/up {rel.round(3)}')
    for dz in (0.,.03):
      rows=[]
      for dx in (0.,.03,.06,.09):
        row=[]
        for dy in (0.,-.04,-.08,-.12,-.16):
            q0=qpos.copy(); q0[:3]+=dx*fwd+dy*left; q0[2]+=dz; p.data.qpos[:]=q0; p.kin.qpos[:]=q0; best=9
            for posture in list(POSTURES)+[qsol[3:]]:
                q,_,miss=reach._solve(xyz,Rm,np.r_[np.zeros(3),posture],np.full(10,np.inf),80); best=min(best,miss)
            row.append(round(best*15,0))
        rows.append(row)
      print(f'   pelvis +{dz*1000:.0f}mm up: miss(mm-equivalent) rows=base forward 0/30/60/90 mm, cols=base right 0/40/80/120/160 mm'); [print('     ',r) for r in rows]
