import time,numpy as np,candidates as C,validate as V
v=C.load('trim_s1.00'); t=time.time(); S=C.stable_poses(v); print('stable poses',[round(p,3) for _,p in S],'%.1fs'%(time.time()-t))
lab=V.Lab('trim_s1.00',mass=.3,pad_friction=1.2)
cands=C.own(v,n_points=30,angles=8,seed=0); print(len(cands),'own candidates')
rng=np.random.default_rng(0); res=[]
for k in rng.choice(len(cands),24,replace=False):
    t=time.time(); r=V.trial(lab,S[0][0],cands[k]['T']); r['s']=round(time.time()-t,1); res.append(r); print(r,flush=True)
