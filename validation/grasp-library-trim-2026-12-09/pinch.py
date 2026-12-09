"""Find a Dex3 pinch posture: thumb pad meets the midpoint of the index and middle pads. The pipeline's shut
posture (HAND_ANGLES) leaves the pads ~20 mm apart (a wrap around a >=20 mm section); the trim wall is ~4.4 mm."""
import mujoco,numpy as np,itertools
from hand import hand_xml,Hand,SHUT
m=mujoco.MjModel.from_xml_string(hand_xml()); d=mujoco.MjData(m); h=Hand(m,d); w=m.body('right_wrist_yaw_link').id
P={n:m.geom('pad_'+n).id for n in ('thumb','index','middle')}; R={n:m.geom_size[g][0] for n,g in P.items()}
lo=m.jnt_range[[m.joint('right_hand_'+f+'_joint').id for f in ('thumb_0','thumb_1','thumb_2','index_0','index_1','middle_0','middle_1')]]
def pads(q):
    d.qpos[h.q]=q; mujoco.mj_kinematics(m,d); Rw=d.xmat[w].reshape(3,3); pw=d.xpos[w]
    return {n:Rw.T@(d.geom_xpos[g]-pw) for n,g in P.items()}
best=[]
for t1,t2,f0,f1 in itertools.product(np.linspace(-1.04,.72,23),np.linspace(-1.74,0,23),np.linspace(0,1.57,23),np.linspace(0,1.74,23)):
    q=np.array([0,t1,t2,f0,f1,f0,f1]); p=pads(q); mid=(p['index']+p['middle'])/2
    gap=np.linalg.norm(p['thumb']-mid)-R['thumb']-R['index']
    best.append((abs(gap),gap,q,p['thumb'],mid))
best.sort(key=lambda r:r[0])
for g,gap,q,t,mid in best[:5]: print('gap %.4f'%gap,np.round(q,2),'thumb',np.round(t,3),'fingers',np.round(mid,3))
np.save('pinch_contact.npy',best[0][2])
