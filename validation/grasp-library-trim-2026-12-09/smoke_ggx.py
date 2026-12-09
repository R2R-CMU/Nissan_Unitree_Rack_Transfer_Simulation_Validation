import collections,numpy as np,candidates as C,validate as V,json
v=C.load('trim_s1.00'); S=C.stable_poses(v); lab=V.Lab('trim_s1.00')
c=C.ggx('ggx/trim_g1_s1.npz')
for i,(rest,p) in enumerate(S):
    out=collections.Counter(); oks=[]
    for k,g in enumerate(c):
        r=V.trial(lab,rest,g['T']); out[r['why']]+=1
        if r['ok']: oks.append((k,g['score'],r['slip_mm']))
    print('pose',i,'p=%.2f'%p,dict(out),'ok:',oks[:8],flush=True)
