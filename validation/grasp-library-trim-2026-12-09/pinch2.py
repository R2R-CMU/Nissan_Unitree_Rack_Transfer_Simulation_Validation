"""Choose a pinch posture whose straight joint-space closing path (c * q, c 0..1) shrinks the thumb-to-finger-pad gap
monotonically and brings the pads together head-on (their final motions opposed along the pinch axis)."""
import mujoco,numpy as np,itertools
from hand import hand_xml,Hand
m=mujoco.MjModel.from_xml_string(hand_xml()); d=mujoco.MjData(m); h=Hand(m,d)
def pads(q):
    d.qpos[h.q]=q; mujoco.mj_kinematics(m,d)
    t=d.geom_xpos[m.geom('pad_thumb').id].copy(); f=(d.geom_xpos[m.geom('pad_index').id]+d.geom_xpos[m.geom('pad_middle').id])/2
    return t,f
C=np.linspace(0,1,21); best=[]
for t1,t2,f0,f1 in itertools.product(np.linspace(-1.04,.72,18),np.linspace(-1.74,0,18),np.linspace(0,1.57,18),np.linspace(0,1.74,18)):
    q=np.array([0,t1,t2,f0,f1,f0,f1]); t,f=pads(q); gap=np.linalg.norm(t-f)-.025
    if abs(gap)>.002: continue
    g=[]; 
    for c in C: a,b=pads(c*q); g.append(np.linalg.norm(a-b)-.025)
    g=np.array(g)
    if np.any(np.diff(g)>1e-4): continue
    a0,b0=pads(.95*q); axis=(f-t)/np.linalg.norm(f-t)
    head=float(((t-a0)@axis)/max(np.linalg.norm(t-a0),1e-9) - ((f-b0)@axis)/max(np.linalg.norm(f-b0),1e-9))/2
    best.append((head,q,g[0]))
best.sort(key=lambda r:-r[0]); print(len(best),'monotone postures')
for hd,q,g0 in best[:6]: print('head-on %.2f'%hd,np.round(q,2),'open gap %.0f mm'%(g0*1000))
np.save('pinch_contact.npy',best[0][1])
