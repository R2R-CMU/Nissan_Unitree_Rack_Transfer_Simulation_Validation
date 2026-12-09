import numpy as np,mujoco,validate as V
from scipy.spatial.transform import Rotation as Rot
lab=V.Lab('ctl_plate',table=False,mass=.3); rest=np.eye(4); rest[2,3]=.3
m=lab.build(rest); d=mujoco.MjData(m); h=V.Hand(m,d)
W=np.eye(4); W[:3,:3]=Rot.from_euler('xyz',[30,40,50],degrees=True).as_matrix(); W[:3,3]=[.2,.1,.6]
V.set_hand(m,d,W)
for k in range(100): mujoco.mj_step(m,d)
w=m.body('right_wrist_yaw_link').id
print('rot err deg',Rot.from_matrix(d.xmat[w].reshape(3,3).T@W[:3,:3]).magnitude()*57.3,'pos err',np.linalg.norm(d.xpos[w]-W[:3,3]))
print('eq data arm',np.round(m.eq_data[m.equality('arm').id],3))
