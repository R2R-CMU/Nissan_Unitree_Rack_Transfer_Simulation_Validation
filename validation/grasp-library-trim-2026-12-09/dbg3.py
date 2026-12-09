import numpy as np,mujoco,candidates as C,validate as V
v=C.load('trim_s1.00'); S=C.stable_poses(v); cs=C.ggx_palm('ggx/trim_g1_s1.npz')
lab=V.Lab('trim_s1.00',table=False,mass=.05)
orig=mujoco.mj_step; log=[]
n=[0]
def step(m,d):
    orig(m,d); n[0]+=1
    if n[0]%100==0: log.append((n[0],round(float(d.xpos[m.body('part').id][2]),3),round(float(d.xpos[m.body('right_wrist_yaw_link').id][2]),3),round(float(d.mocap_pos[0][2]),3),int(d.eq_active[m.equality('hold').id])))
V.mujoco.mj_step=step
for c in cs[:12]:
    log.clear(); n[0]=0
    r=V.trial(lab,S[0][0],c['T'],posture='wrap',wrist=True,open_approach=True)
    if r['why']=='dropped': print(r['failed_at'],r['slip_mm'],'(step, part z, wrist z, mocap z, hold)',log); break
