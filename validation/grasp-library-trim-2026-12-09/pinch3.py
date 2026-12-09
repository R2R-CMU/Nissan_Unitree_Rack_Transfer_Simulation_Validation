"""Choose the pinch posture by closing the hand on a 4.4 mm plate (an edge 8 mm in front of the pinch point, the
wall continuing 50 mm away from the palm): along the straight joint path c*q from the 30 mm preshape, the first hand
geoms to touch the plate must be the thumb pad on one side and the index/middle pads on the other, at nearly the same
c, with no other link touching first. Candidates: the monotone, head-on postures of pinch2.py."""
import mujoco,numpy as np,itertools
from hand import hand_xml,Hand
import validate as V
WALL=.0044
plate='<body name="plate" mocap="true" pos="0 0 0"><geom name="plate" type="box" size="%g .03 .029" pos="0 0 .021" contype="1" conaffinity="1"/></body>'%(WALL/2)
m=mujoco.MjModel.from_xml_string(hand_xml(part_xml=plate)); d=mujoco.MjData(m); h=Hand(m,d)
pg=m.geom('plate').id; pads={m.geom('pad_'+n).id:n for n in ('thumb','index','middle')}
def pads_at(q):
    d.qpos[h.q]=q; mujoco.mj_kinematics(m,d)
    t=d.geom_xpos[m.geom('pad_thumb').id].copy(); f=(d.geom_xpos[m.geom('pad_index').id]+d.geom_xpos[m.geom('pad_middle').id])/2
    return t,f
def frame(q):
    V.PINCH_Q=q; return V.pinch_frame(m,d,h)
cands=[]
for t1,t2,f0,f1 in itertools.product(np.linspace(-1.04,.72,18),np.linspace(-1.74,0,18),np.linspace(0,1.57,18),np.linspace(0,1.74,18)):
    q=np.array([0,t1,t2,f0,f1,f0,f1]); t,f=pads_at(q)
    if abs(np.linalg.norm(t-f)-.025)<.002: cands.append(q)
print(len(cands),'contact postures')
res=[]
for q in cands:
    F=frame(q); W=np.linalg.inv(F)            # plate frame = world origin; hand placed so its pinch frame is there
    V.PINCH_Q=q; cpre=V.preshape(m,d,h)
    first={}; bad=None
    for c in np.linspace(cpre,1,40):
        d.qpos[h.q]=c*q; V.set_hand(m,d,W); mujoco.mj_forward(m,d)
        for con in d.contact[:d.ncon]:
            if pg not in (con.geom1,con.geom2): continue
            g=con.geom2 if con.geom1==pg else con.geom1
            if g in pads: first.setdefault(pads[g],c)
            elif bad is None and len(first)<3: bad=(m.body(m.geom_bodyid[g]).name,round(c,2))
        if len(first)==3: break
    ok=len(first)==3 and bad is None
    if ok:
        spread=max(first.values())-min(first.values())
        res.append((spread,q,first))
res.sort(key=lambda r:r[0]); print(len(res),'postures where the three pads touch first')
for s,q,f in res[:6]: print('spread %.3f'%s,np.round(q,2),{k:round(v,2) for k,v in f.items()})
if res: np.save('pinch_contact.npy',res[0][1])
