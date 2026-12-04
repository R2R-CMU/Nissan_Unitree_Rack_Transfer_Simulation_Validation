"""Part 7 (S11 pillar), whole carry: rotation in hand vs end of 'close' every 0.5 s, which non-robot bodies/geoms the
pillar touches in each 0.5 s window (first letter: s=source cart, t=target cart, o=other), and the distance from the
pelvis to the D11 dock (rack-local target). Scorer-side."""
import json,glob,numpy as np,mujoco,collections
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for f in sorted(glob.glob(R+'stock-posture3-gh-[0-9]*-shipment')):
    o=json.load(open(f+'/onboard-score.json'))['by_order'][6]
    t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']; ap=np.array([str(v) for v in t['active_part']]); tm=t['time']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
    b=m.body(collections.Counter(ap[oi==6]).most_common(1)[0][0]).id
    cl=np.where((oi==6)&(ph=='close'))[0]; ca=np.where((oi==6)&(ph=='carry'))[0]
    if not len(ca): continue
    d.qpos[:]=q[cl[-1]]; mujoco.mj_kinematics(m,d); R0=d.site_xmat[sid].reshape(3,3).T@d.xmat[b].reshape(3,3)
    row=[]
    for w0 in range(0,len(ca),25):
        win=ca[w0:w0+25]; touch=set()
        for i in win[::3]:
            d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
            for c in d.contact[:d.ncon]:
                g=c.geom2 if m.geom_bodyid[c.geom1]==b else (c.geom1 if m.geom_bodyid[c.geom2]==b else None)
                if g is None: continue
                bn=m.body(m.geom_bodyid[g]).name
                if m.body_rootid[m.geom_bodyid[g]]==m.body_rootid[m.jnt_bodyid[0]]: continue
                touch.add('s' if bn=='source_cart' else 't' if bn=='target_cart' else 'o')
        i=win[-1]; d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
        a=np.degrees(np.arccos(np.clip((np.trace(R0.T@(d.site_xmat[sid].reshape(3,3).T@d.xmat[b].reshape(3,3)))-1)/2,-1,1)))
        row.append('%3.0f%s'%(a,''.join(sorted(touch)) or '.'))
    print(f.split('gh-')[1][:10],'ok  ' if o['accepted'] else 'FAIL',' '.join(row))
