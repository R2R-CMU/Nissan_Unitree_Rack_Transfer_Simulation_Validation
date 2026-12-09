import candidates as C,validate as V
v=C.load('trim_s1.00'); S=C.stable_poses(v); lab=V.Lab('trim_s1.00'); lab.verbose=True
cands=C.own(v,n_points=30,angles=8,seed=0)
for k in (39,41,43,144,217): print(k,V.trial(lab,S[0][0],cands[k]['T']))
