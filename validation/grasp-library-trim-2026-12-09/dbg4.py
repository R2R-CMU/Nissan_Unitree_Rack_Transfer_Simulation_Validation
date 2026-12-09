import numpy as np,mujoco,validate as V
lab=V.Lab('ctl_plate',table=False,mass=.3)
rest=np.eye(4); rest[2,3]=.3
T=np.eye(4); T[:3,3]=[0,0,-.052]
orig=mujoco.mj_step; cnt=[0]
def step(m,d):
    orig(m,d); cnt[0]+=1
    if cnt[0] in (1,250,400,500,700):
        h=V.Hand(m,d); t=d.geom_xpos[m.geom('pad_thumb').id]; f=(d.geom_xpos[m.geom('pad_index').id]+d.geom_xpos[m.geom('pad_middle').id])/2
        from scipy.spatial.transform import Rotation as Rot; mq=d.mocap_quat[0]; print('rot err deg', round(float(Rot.from_quat(mq,scalar_first=True).inv().__mul__(Rot.from_matrix(d.xmat[m.body('right_wrist_yaw_link').id].reshape(3,3))).magnitude()*57.3),1));print('mocap',np.round(d.mocap_pos[0],3),'wrist',np.round(d.xpos[m.body('right_wrist_yaw_link').id],3),'eq',d.eq_active[:],m.eq_obj1id,m.eq_obj2id);print(cnt[0],'q',np.round(d.qpos[h.q],2),'pad mid',np.round((t+f)/2,3),'part',np.round(d.xpos[m.body('part').id],3),'ncon',d.ncon,
              [ (m.body(m.geom_bodyid[c.geom1]).name,m.body(m.geom_bodyid[c.geom2]).name) for c in d.contact[:d.ncon]][:4])
V.mujoco.mj_step=step
print(V.trial(lab,rest,T,posture='pinch'))
