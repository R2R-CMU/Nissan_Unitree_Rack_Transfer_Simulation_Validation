import json,collections,numpy as np,mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
MD='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-backdoor-release/mechanism/'
P=json.load(open(MD+'perplace.json')); r=[x for x in P if x['kind']=='order' and not x['acc'] and x['dest'] in (1,3)][0]; run=r['run']
t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']; V=t['qvel']; U=t['ctrl']; ap=np.array([str(v) for v in t['active_part']]); oi=t['order_index']; ph=np.array([str(v) for v in t['phase']])
m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m)
print('neq',m.neq,'eq types',list(m.eq_type))
part=collections.Counter(ap[oi==r['order']]).most_common(1)[0][0]; pb=m.body(part).id; dof=m.jnt_dofadr[m.body_jntadr[pb]]
idx=np.where((oi==r['order'])&(ph=='lower'))[0]; g1=g2=0; errs=[]
for i in idx[:50]:
    d.qpos[:]=Q[i]; d.qvel[:]=V[i]; d.ctrl[:]=U[i]; mujoco.mj_forward(m,d)
    for c in d.contact[:d.ncon]:
        b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
        if b1==pb: g1+=1
        elif b2==pb: g2+=1
    fd=(V[i+1,dof:dof+3]-V[i-1,dof:dof+3])/(tm[i+1]-tm[i-1]); errs.append((d.qacc[dof:dof+3],fd))
print('door as geom1',g1,'as geom2',g2)
e=np.array(errs); print('door lin acc: mj_forward vs finite-diff, median |.| %.2f v %.2f m/s2, corr %.2f'%(np.median(np.linalg.norm(e[:,0],axis=1)),np.median(np.linalg.norm(e[:,1],axis=1)),np.corrcoef(e[:,0].ravel(),e[:,1].ravel())[0,1]))
