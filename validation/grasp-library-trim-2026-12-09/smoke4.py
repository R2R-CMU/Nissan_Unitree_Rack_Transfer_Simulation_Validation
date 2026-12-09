import collections,numpy as np,candidates as C,validate as V
v=C.load('trim_s1.00'); S=C.stable_poses(v); lab=V.Lab('trim_s1.00',table=False); lab.verbose=True
cm=v.center_mass
for name,cands in (('own',C.own(v,n_points=30,angles=8,seed=0)),('ggx',C.ggx('ggx/trim_g1_s1.npz'))):
    for c in cands:
        r=V.trial(lab,S[0][0],c['T'])
        if not r['why'].startswith('blocked') and r['why']!='no_contact':
            print(name,'com_dist %.0f mm'%(1000*np.linalg.norm(c['T'][:3,3]-cm)),r['why'],r['failed_at'],r['slip_mm'],r['turn_deg'],r['pad_normal_N'],r['by_body_N'])
