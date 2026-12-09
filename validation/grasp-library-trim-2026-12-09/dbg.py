import numpy as np,mujoco,candidates as C,validate as V
v=C.load('trim_s1.00'); S=C.stable_poses(v); lab=V.Lab('trim_s1.00',table=False)
m=lab.build(S[0][0]); b=m.body('part').id
print('mass',m.body_mass[b],'inertia',m.body_inertia[b],'ipos',m.body_ipos[b],'nmesh geoms',(m.geom_bodyid==b).sum())
print('eq',[(m.equality(i).name,m.eq_solref[i]) for i in range(m.neq)],'timestep',m.opt.timestep)
# free-fall sanity: part alone, no hand nearby, weld released
d=mujoco.MjData(m); d.eq_active[m.equality('hold').id]=0
j=m.joint('hand_free').qposadr[0]; d.qpos[j:j+3]=[0,0,1.5]; d.mocap_pos[0]=[0,0,1.5]
mujoco.mj_forward(m,d); z0=d.xpos[b].copy()
for k in range(100): mujoco.mj_step(m,d)
print('free fall 0.2 s dz %.3f (expect -0.196)'%(d.xpos[b][2]-z0[2]), 'ncon',d.ncon)
