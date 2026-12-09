import numpy as np,mujoco,validate as V
from hand import hand_xml,Hand
m=mujoco.MjModel.from_xml_string(hand_xml()); d=mujoco.MjData(m); h=Hand(m,d)
F=V.pinch_frame(m,d,h)
T=np.eye(4); T[:3,3]=[.1,.2,.3]
W=T@np.linalg.inv(F); d.qpos[h.q]=V.PINCH_Q; V.set_hand(m,d,W); mujoco.mj_kinematics(m,d)
t=d.geom_xpos[m.geom('pad_thumb').id]; f=(d.geom_xpos[m.geom('pad_index').id]+d.geom_xpos[m.geom('pad_middle').id])/2
print('pad midpoint',np.round((t+f)/2,4),'target',T[:3,3]); print('closing axis',np.round((f-t)/np.linalg.norm(f-t),3),'target X',T[:3,0])
w=m.body('right_wrist_yaw_link').id; print('wrist pos',np.round(d.xpos[w],4),'W',np.round(W[:3,3],4)); print('hand body pos', np.round(d.xpos[m.body('hand').id],4))
