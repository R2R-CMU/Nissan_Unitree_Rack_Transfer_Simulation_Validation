import collections,time,numpy as np,candidates as C,validate as V,sys
v=C.load('trim_s1.00'); S=C.stable_poses(v)
for table in (False,True):
    lab=V.Lab('trim_s1.00',table=table); t=time.time()
    for name,cands in (('own',C.own(v,n_points=30,angles=8,seed=0)),('ggx',C.ggx('ggx/trim_g1_s1.npz'))):
        out=collections.Counter()
        for c in cands: out[V.trial(lab,S[0][0],c['T'])['why']]+=1
        print('table' if table else 'no-table',name,len(cands),dict(out),'%.0fs'%(time.time()-t),flush=True)
