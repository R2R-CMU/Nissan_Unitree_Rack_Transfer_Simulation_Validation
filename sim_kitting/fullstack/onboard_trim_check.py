"""Compare two right-hand grips at checkpoints in a recorded, physically loaded turn."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

from .free_wrist_turn import rotation_error


def check(folder):
    scene=folder/'scene.xml'
    xml=scene.read_text()
    meshdir=ET.fromstring(xml).find('compiler').get('meshdir')
    if not Path(meshdir).exists():
        old_root=meshdir.split('/robot/')[0]
        xml=xml.replace(old_root+'/',str(Path(__file__).resolve().parents[2])+'/')
    model=mujoco.MjModel.from_xml_string(xml)
    model.opt.timestep=.004
    qa=model.jnt_qposadr[model.actuator_trnid[:,0]]
    va=model.jnt_dofadr[model.actuator_trnid[:,0]]
    torque_bounds=model.jnt_actfrcrange[model.actuator_trnid[:,0]].T
    digits=['thumb_0','thumb_1','thumb_2','index_0','index_1','middle_0','middle_1']
    joints=np.array([model.actuator('right_hand_'+n+'_joint').id for n in digits])
    qbounds=model.jnt_range[model.actuator_trnid[joints,0]].T
    rows=[]
    with np.load(folder/'robot-bus.npz') as bus,np.load(folder/'trajectory.npz') as tr:
        turn=np.flatnonzero(tr['phase']=='orient_payload')[0]
        name=str(tr['active_part'][turn])
        for increment in (0,49,99):
            start=turn+increment
            for enabled in (False,True):
                data=mujoco.MjData(model)
                data.qpos[:]=tr['qpos'][start]
                data.qvel[:]=tr['qvel'][start]
                data.time=float(tr['time'][start])
                mujoco.mj_forward(model,data)
                hand=data.site('grasp_center')
                part=data.body(name)
                reference=hand.xmat.reshape(3,3).T@part.xmat.reshape(3,3)
                offset=hand.xmat.reshape(3,3).T@(part.xpos-hand.xpos)
                opposition=tripod=0
                for k in range(start,start+130):
                    u=min(1.,(k-start)/25.)*enabled
                    u=u*u*(3.-2*u)
                    command,kp,kd=(bus[key][k].copy() for key in ('command','kp','kd'))
                    bias=np.array([0.,-.30,-.10,0.,0.,.12,.10])
                    command[joints]=np.clip(command[joints]+u*bias,*qbounds)
                    kp[joints]*=1.+.8*u
                    kd[joints]*=np.sqrt(1.+.8*u)
                    for _ in range(5):
                        torque=kp*(command-data.qpos[qa])-kd*data.qvel[va]
                        data.ctrl[:]=np.clip(torque,*torque_bounds)
                        mujoco.mj_step(model,data)
                    mujoco.mj_forward(model,data)
                    fingers=set()
                    for c in data.contact[:data.ncon]:
                        bodies={model.body(int(model.geom_bodyid[g])).name for g in c.geom}
                        if name in bodies:
                            fingers.update(b.split('_')[2] for b in bodies if b.startswith('right_hand_'))
                    opposition+=int('thumb' in fingers and len(fingers)>1)
                    tripod+=int(len(fingers)==3)
                r=hand.xmat.reshape(3,3).T
                rows.append(dict(start_s=float(tr['time'][start]),opposition_preload=enabled,
                                 relative_rotation_deg=round(np.rad2deg(np.linalg.norm(rotation_error(
                                     r@part.xmat.reshape(3,3),reference))),2),
                                 relative_displacement_mm=round(1000*np.linalg.norm(r@(part.xpos-hand.xpos)-offset),2),
                                 touch_samples=130,opposed_fingers=opposition,all_three_digits=tripod))
    return dict(backend=mujoco.__version__, experiment='2.6 s native MuJoCo branches from a saved G1 turn. '
                'Recorded arm and leg targets drive free-base physics. Only the hand commands and PD gains differ.',
                archived_files_sha256={n:sha256((folder/n).read_bytes()).hexdigest()
                                       for n in ('scene.xml','trajectory.npz','robot-bus.npz')},rows=rows)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--out',required=True,type=Path)
    args=parser.parse_args()
    args.out.write_text(json.dumps(check(args.run),indent=2)+'\n')
