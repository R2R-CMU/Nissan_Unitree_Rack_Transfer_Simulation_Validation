import collections,candidates as C,validate as V
v=C.load('trim_s1.00'); S=C.stable_poses(v); cs=C.ggx_palm('ggx/trim_g1_s1.npz')
for mass in (.05,.3):
    for pf in (1.2,3.0):
        lab=V.Lab('trim_s1.00',table=False,mass=mass,pad_friction=pf)
        R=[V.trial(lab,S[0][0],c['T'],posture='wrap',wrist=True,open_approach=True) for c in cs[:60]]
        out=collections.Counter(r['why'] for r in R); fa=collections.Counter(r.get('failed_at') for r in R if 'failed_at' in r)
        print('mass',mass,'pad friction',pf,dict(out),'failed at',dict(fa),flush=True)
