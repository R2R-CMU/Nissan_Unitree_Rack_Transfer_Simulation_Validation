import collections,numpy as np,candidates as C,validate as V
v=C.load('trim_s1.00'); S=C.stable_poses(v); cs=C.ggx_palm('ggx/trim_g1_s1.npz'); cm=v.center_mass
for mass in (.15,.3):
    lab=V.Lab('trim_s1.00',table=False,mass=mass); rows=[]
    for c in cs:
        r=V.trial(lab,S[0][0],c['T'],posture='pinch',wrist=True,open_approach=True)
        if r['why'].startswith('blocked') or r['why']=='no_contact': continue
        T=c['T']@V.pinch_frame(*(lambda m:(m,V.mujoco.MjData(m),V.Hand(m,V.mujoco.MjData(m))))(lab.build(S[0][0]))) if False else None
        rows.append((r['why'],r['failed_at'],r['slip_mm'],r['turn_deg']))
    print('mass',mass,collections.Counter(w for w,*_ in rows),'failed at',collections.Counter(f for _,f,*_ in rows))
    sl=np.array([s for _,_,s,_ in rows]); tu=np.array([t for *_,t in rows])
    print('  final slip mm pct 25/50/75',np.round(np.percentile(sl,[25,50,75]),1),'turn deg',np.round(np.percentile(tu,[25,50,75]),1))
