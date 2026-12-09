import collections,numpy as np,mujoco,candidates as C,validate as V
v=C.load('trim_s1.00'); S=C.stable_poses(v); lab=V.Lab('trim_s1.00',table=False)
cs=C.ggx_palm('ggx/trim_g1_s1.npz')
for posture in ('wrap','pinch'):
    out=collections.Counter(V.trial(lab,S[0][0],c['T'],posture=posture,wrist=True,open_approach=True)['why'] for c in cs)
    print(posture,'open approach',dict(out),flush=True)
# which hand bodies collide at the grasp pose, open hand
m=lab.build(S[0][0]); d=mujoco.MjData(m); h=V.Hand(m,d); cnt=collections.Counter(); pens=[]
pb=m.body('part').id
for c in cs:
    d.qpos[h.q]=0; V.set_hand(m,d,c['T']); mujoco.mj_forward(m,d); worst=0
    for k in d.contact[:d.ncon]:
        bs=(m.geom_bodyid[k.geom1],m.geom_bodyid[k.geom2])
        if pb in bs and -k.dist>.002:
            o=bs[1] if bs[0]==pb else bs[0]; cnt[m.body(o).name]+=1; worst=max(worst,-k.dist)
    pens.append(worst)
print('colliding bodies (contacts >2mm)',dict(cnt)); print('worst penetration mm pct 10/50/90',np.round(np.percentile(pens,[10,50,90])*1000,1))
