"""Scorer-side: finger opening vs command and finger-part contacts through open/withdraw. Diagnostic only."""
import sys,json
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts(); np.set_printoptions(precision=2,suppress=True,linewidth=220)
F=['thumb_0','thumb_1','thumb_2','middle_0','middle_1','index_0','index_1']
for f in map(Path,sys.argv[1:]):
    m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m); tr=np.load(f/'trajectory.npz'); bus=np.load(f/'robot-bus.npz'); s=json.loads((f/'onboard-score.json').read_text())['by_order'][0]
    cal=mujoco.MjModel.from_xml_path(str(f/'robot-calibration.xml')); act=[cal.actuator('right_hand_'+n+'_joint').id for n in F]
    qa=[m.joint('right_hand_'+n+'_joint').qposadr.item() for n in F]; unit=str(tr['active_part'][0]); body=m.body(unit).id; names=[m.body(b).name for b in m.geom_bodyid]
    print('==',f.name[6:],s['family'][:10],'D%02d'%s['destination'],'SEATED' if s['accepted'] else 'failed','| joints',F)
    ph=tr['phase']; t=tr['time']
    for p,fr in (('lower',1.),('open',.0),('open',.5),('open',1.),('withdraw',.1),('withdraw',.25),('withdraw',.5)):
        idx=np.flatnonzero(ph==p)
        if not len(idx): continue
        i=idx[int(fr*(len(idx)-1))]; d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d); mujoco.mj_comPos(m,d); mujoco.mj_collision(m,d)
        pair=d.contact.geom[:d.ncon]; side=m.geom_bodyid[pair]==body; sel=(side[:,0]|side[:,1])&(d.contact.dist[:d.ncon]<=.0005); nb=np.where(side[sel,0],pair[sel,1],pair[sel,0])
        touch=sorted({names[g].replace('right_hand_','').replace('_link','') for g in nb if names[g].startswith('right_hand_') or 'wrist' in names[g]}); other=sorted({m.geom(g).name[-12:] for g in nb if not names[g].startswith('right_')})
        print(f'  {t[i]:6.2f} {p:8s}@{fr:<4} encoder {tr["qpos"][i][qa]} command {bus["command"][i][act]} | on part: {touch} | part also on: {other}')
