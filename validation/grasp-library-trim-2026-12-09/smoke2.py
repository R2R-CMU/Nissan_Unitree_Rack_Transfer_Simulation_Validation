import time,collections,numpy as np,candidates as C,validate as V,sys
v=C.load('trim_s1.00'); S=C.stable_poses(v)
lab=V.Lab('trim_s1.00',mass=.3,pad_friction=1.2)
cands=C.own(v,n_points=30,angles=8,seed=0); t=time.time(); out=collections.Counter(); oks=[]
for k,c in enumerate(cands):
    r=V.trial(lab,S[0][0],c['T']); out[r['why']]+=1
    if r['why']!='blocked': print(k,r,flush=True)
print(out,'%.0fs'%(time.time()-t))
