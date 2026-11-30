"""Scorer-side summary of the placement of each run: part vs seat pose at phase ends, and whether the part followed the hand out."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
register_nissan_parts()
for f in sys.argv[1:]:
    f=Path(f); m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m); tr=np.load(f/'trajectory.npz'); s=json.loads((f/'onboard-score.json').read_text())
    o=s['by_order'][0]; unit=str(tr['active_part'][0]); body=m.body(unit).id; goal,des=target_point(m,body,o['destination']-1,o['family']); Rr=rz(YAW['target']); tool=m.site('grasp_center').id
    names=[m.body(b).name for b in m.geom_bodyid]; hand=np.array([n.startswith('right_hand_') for n in names])
    ph=tr['phase']; t=tr['time']; out={}
    def at(i):
        d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d); mujoco.mj_comPos(m,d); mujoco.mj_collision(m,d)
        e=Rr.T@(d.xpos[body]-goal); R=d.xmat[body].reshape(3,3); ang=math.degrees(math.acos(np.clip((np.trace(des.T@R)-1)/2,-1,1)))
        pair=d.contact.geom[:d.ncon]; side=m.geom_bodyid[pair]==body; sel=(side[:,0]|side[:,1])&(d.contact.dist[:d.ncon]<=.0005); nb=np.where(side[sel,0],pair[sel,1],pair[sel,0])
        touching=sorted({names[g].replace('right_hand_','').replace('_link','') for g in nb if hand[g]}); other=sorted({m.geom(g).name.split('_',2)[-1][:14] for g in nb if not hand[g]})
        return np.round(1000*e).astype(int).tolist(), round(ang), touching, other, np.round(1000*(Rr.T@(d.site_xpos[tool]-goal))).astype(int).tolist()
    row=[f.name.split('-head')[0][6:], o['family'][:6], 'D%02d'%o['destination'], 'seat' if o['accepted'] else 'FAIL']
    for p in ('insert','lower','open'):
        idx=np.flatnonzero(ph==p)
        if len(idx): e,a,tch,oth,h=at(idx[-1]); row.append(f'{p}_end part{e} a{a} hand{h} fingers{tch} rack{oth}')
    idx=np.flatnonzero(ph=='withdraw')
    if len(idx):
        for frac in (.35,1.):
            e,a,tch,oth,h=at(idx[int(frac*(len(idx)-1))]); row.append(f'withdraw@{frac} part{e} a{a} hand{h} fingers{tch}')
    print(' | '.join(row))
