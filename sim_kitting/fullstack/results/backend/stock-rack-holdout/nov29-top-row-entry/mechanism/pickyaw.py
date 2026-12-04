"""Scorer-side diagnostic: true hatch yaw in the source pocket at start, true hand yaw at close, and their difference."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
H=Path('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout')
RUNS=Path('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard')
for study,arm in zip(sys.argv[1::2],sys.argv[2::2]):
    res=json.load(open(H/study/'results.json'))
    for x in sorted((x for x in res['rows'] if x['arm']==arm and x['family']=='Hatch'),key=lambda x:x['source']):
        f=RUNS/x['run']; tr=np.load(f/'trajectory.npz',allow_pickle=True); ph=[str(v) for v in tr['phase']]
        m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m)
        body=m.body(str(tr['active_part'][0])).id; tool=m.site('grasp_center').id
        def st(i):
            d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d); return d.site_xmat[tool].reshape(3,3).copy(), d.xmat[body].reshape(3,3).copy(), d.xpos[body].copy()
        T,P,p0=st(0); yaw0=math.degrees(math.atan2(P[1,0],P[0,0]))
        out='part yaw at start %6.1f°'%yaw0
        for name in ('close','lift','extract'):
            if name in ph:
                i=ph.index(name); T,P,pp=st(i); rel=T.T@P
                out+=' | %s: part yaw %6.1f° moved %3.0f mm, part-in-hand yaw %5.1f°'%(name,math.degrees(math.atan2(P[1,0],P[0,0])),1000*np.linalg.norm(pp-p0),math.degrees(math.atan2(rel[1,0],rel[0,0])))
        print('S%02d %-24s %s'%(x['source'],('SEATED' if x['seated'] else x['stop'])[:24],out))
