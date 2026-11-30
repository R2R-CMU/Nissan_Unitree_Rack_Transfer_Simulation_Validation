"""Scorer-side: part pose relative to the scored seat pose (rack frame) at placement phase boundaries. Not available to control."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
register_nissan_parts(); np.set_printoptions(precision=3,suppress=True)
for f in sys.argv[1:]:
    f=Path(f); m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m); tr=np.load(f/'trajectory.npz'); s=json.loads((f/'onboard-score.json').read_text())
    o=s['by_order'][0]; unit=str(tr['active_part'][0]); body=m.body(unit).id; goal,des=target_point(m,body,o['destination']-1,o['family']); Rr=rz(YAW['target'])
    tool=m.site('grasp_center').id
    print('==',f.name[6:],o['family'][:10],'D%02d'%o['destination'],'seated',o['accepted'],o['stop'])
    ph=tr['phase']; t=tr['time']; last=None
    for i in range(len(t)):
        p=str(ph[i])
        if p in ('preinsert','insert','lower','open','withdraw','verify_placement') and (p!=last or i%50==0 or i==len(t)-1):
            last=p; d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d)
            e=Rr.T@(d.xpos[body]-goal); R=d.xmat[body].reshape(3,3); ang=math.degrees(math.acos(np.clip((np.trace(des.T@R)-1)/2,-1,1)))
            h=Rr.T@(d.site_xpos[tool]-goal)
            print(f'  {t[i]:6.2f} {p:16s} part-goal (rack x=depth,y=lateral,z) mm {np.round(1000*e)} ang {ang:5.1f} | hand-goal mm {np.round(1000*h)}')
