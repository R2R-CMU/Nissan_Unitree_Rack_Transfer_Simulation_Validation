"""Scorer-side: true part pose in the hand frame over time (slip/rotation within the grasp) and vs the scored seat orientation."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_score import target_point
register_nissan_parts(); np.set_printoptions(precision=0,suppress=True)
def ang(A,B): return math.degrees(math.acos(np.clip((np.trace(A.T@B)-1)/2,-1,1)))
for f in map(Path,sys.argv[1:]):
    m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m); tr=np.load(f/'trajectory.npz'); s=json.loads((f/'onboard-score.json').read_text())['by_order'][0]
    unit=str(tr['active_part'][0]); body=m.body(unit).id; tool=m.site('grasp_center').id; goal,des=target_point(m,body,s['destination']-1,s['family'])
    print('==',f.name[6:],s['family'][:10],'D%02d'%s['destination'],'seated',s['accepted']); ref=None; last=None
    for i in range(0,len(tr['time']),5):
        p=str(tr['phase'][i])
        if p not in ('lift','extract','inspect_load','carry','orient_payload','preinsert','insert','lower','open'): continue
        d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d); T=d.site_xmat[tool].reshape(3,3); off=T.T@(d.xpos[body]-d.site_xpos[tool]); Rh=T.T@d.xmat[body].reshape(3,3)
        if p=='inspect_load' and ref is None or (ref is None and p=='carry'): ref=(off.copy(),Rh.copy())
        if p!=last or i%100==0:
            last=p; print(f"  {tr['time'][i]:6.2f} {p:14s} part in hand mm {1000*off} | rotation in hand since inspection {ang(ref[1],Rh) if ref else float('nan'):5.1f} deg, shift {1000*np.linalg.norm(off-ref[0]) if ref else float('nan'):5.1f} mm | vs seat orientation {ang(des,d.xmat[body].reshape(3,3)):5.1f} deg")
