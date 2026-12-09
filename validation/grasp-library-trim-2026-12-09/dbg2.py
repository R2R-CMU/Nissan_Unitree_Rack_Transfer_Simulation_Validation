import numpy as np,candidates as C,validate as V
v=C.load('trim_s1.00'); S=C.stable_poses(v); lab=V.Lab('trim_s1.00',table=False); lab.verbose=True
cm=v.center_mass; n=0
for c in C.own(v,n_points=30,angles=8,seed=0):
    r=V.trial(lab,S[0][0],c['T'])
    if 'release' in r: print('com %.0f'%(1000*np.linalg.norm(c['T'][:3,3]-cm)),r['why'],r['failed_at'],r['release'],r['pad_normal_N']); n+=1
    if n>=8: break
