"""Scorer-side: during close and lift for hatch runs, part-in-hand yaw over time, with which hand links and fixtures touch the part."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
RUNS=Path('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard')
for run in sys.argv[1:]:
    f=RUNS/run; tr=np.load(f/'trajectory.npz',allow_pickle=True); ph=[str(v) for v in tr['phase']]
    m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m)
    body=m.body(str(tr['active_part'][0])).id; tool=m.site('grasp_center').id
    print('==',run[-34:]); last=None
    idx=[i for i,p in enumerate(ph) if p in ('close','lift')]
    for i in idx[::max(1,len(idx)//28)]:
        d.qpos[:]=tr['qpos'][i]; mujoco.mj_forward(m,d); T=d.site_xmat[tool].reshape(3,3); rel=T.T@d.xmat[body].reshape(3,3)
        off=1000*(T.T@(d.xpos[body]-d.site_xpos[tool]))
        touch=set()
        for c in d.contact[:d.ncon]:
            b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
            if body in (b1,b2) and c.dist<=0:
                o=b2 if b1==body else b1; g=c.geom2 if b1==body else c.geom1
                n=m.body(o).name; touch.add(n.replace('right_hand_','').replace('_link','') if 'hand' in n else (m.geom(g).name or n).split('_',2)[-1])
        print(f"  {float(tr['time'][i]):6.2f} {ph[i]:5s} yaw {math.degrees(math.atan2(rel[1,0],rel[0,0])):5.1f}° offset in hand ({off[0]:4.0f} {off[1]:4.0f} {off[2]:4.0f}) hand z {1000*d.site_xpos[tool][2]:5.0f}  touching: {' '.join(sorted(touch))}")
