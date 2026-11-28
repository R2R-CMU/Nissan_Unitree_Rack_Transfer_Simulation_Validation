"""Independently identify the first unsupported fall and the last opposing-finger hold."""
import json,sys
from pathlib import Path
import mujoco,numpy as np
def evaluate(folder):
    series=np.load(folder/'trajectory.npz')
    m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml')); d=mujoco.MjData(m)
    bid=m.body('part_03').id; hand=lambda g:m.body(m.geom_bodyid[g]).name.startswith('right_hand')
    start=None; unsupported=None; free_at=None; drop=None;floor=None;last_held=None;last_before=None
    rows=[]
    for i,(t,q) in enumerate(zip(series['time'],series['qpos'])):
        t=float(t);phase=str(series['phase'][i]);d.qpos[:]=q
        mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
        pair=d.contact.geom[:d.ncon]; side=m.geom_bodyid[pair]==bid
        sel=(side[:,0]|side[:,1]) & (d.contact.dist[:d.ncon]<=.0005)
        other=np.where(side[sel,0],pair[sel,1],pair[sel,0])
        links=sorted({m.body(m.geom_bodyid[g]).name for g in other})
        finger_names=sorted({h.split('_')[2] for h in links if h.startswith('right_hand')})
        if any(hand(g) for g in other) and start is None:start=t
        if start is None:continue
        z=d.body('part_03').xpos[2];grip='thumb' in finger_names and bool(set(finger_names)&{'index','middle'})
        if grip:last_held=(round(t,3),phase,finger_names)
        if unsupported is not None and unsupported-z>=.030 and drop is None:
            drop=dict(t=round(t,3),phase=phase,z=round(z,3),previous_grip=last_before,unchecked_fall_started_at=free_at)
        if len(other):
            unsupported=None
            if m.geom('floor').id in other and floor is None:floor=round(t,3)
        else:
            if unsupported is None:
                free_at=(round(t,3),phase)
                last_before=last_held
            unsupported=max(z,unsupported if unsupported is not None else z)
    return dict(first_unsupported_30mm=drop,first_floor_contact_s=floor,final_dual_digit_contact=last_held)
if __name__=='__main__':
   r=evaluate(Path(sys.argv[1]));print(json.dumps(r))
