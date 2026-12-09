import numpy as np,mujoco
from scipy.spatial.transform import Rotation as Rot
from hand import hand_xml,Hand
import validate as V
base=hand_xml()
for name,xml in (('current',base),('torquescale 50',base.replace('solref="-20000 -283"','solref="-20000 -283" torquescale="50"')),
                 ('default solref',base.replace('solref="-20000 -283"','')),):
    m=mujoco.MjModel.from_xml_string(xml); d=mujoco.MjData(m); h=Hand(m,d)
    W=np.eye(4); W[:3,:3]=Rot.from_euler('xyz',[30,40,50],degrees=True).as_matrix(); W[:3,3]=[.2,.1,.6]
    V.set_hand(m,d,W); errs=[]
    for k in range(500):
        h.drive(.8,shut=V.PINCH_Q); mujoco.mj_step(m,d)
        if k%100==99: errs.append(round(Rot.from_matrix(d.xmat[m.body('right_wrist_yaw_link').id].reshape(3,3).T@W[:3,:3]).magnitude()*57.3,1))
    print(name,errs,'hand body inertia',m.body_inertia[m.body('hand').id])
