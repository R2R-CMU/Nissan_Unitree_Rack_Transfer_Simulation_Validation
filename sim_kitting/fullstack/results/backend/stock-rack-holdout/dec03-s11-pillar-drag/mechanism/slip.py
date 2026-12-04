"""Part rotation in the hand (grasp site frame) during carry, per part position, 16 adopted-controller orders; and for
part 7 the time course (rotation relative to carry start) with the phase/time when it passes 30 deg. Scorer-side."""
import json,glob,numpy as np,mujoco,collections
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
S=collections.defaultdict(list); T=[]
for f in sorted(glob.glob(R+'stock-posture3-gh-[0-9]*-shipment')):
    sc=json.load(open(f+'/onboard-score.json'))
    t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']; ap=np.array([str(v) for v in t['active_part']]); tm=t['time']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
    for n,o in enumerate(sc['by_order']):
        idx=np.where((oi==n)&(ph=='carry'))[0]
        if len(idx)<5: continue
        b=m.body(collections.Counter(ap[oi==n]).most_common(1)[0][0]).id
        def R_(i):
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return d.site_xmat[sid].reshape(3,3).T@d.xmat[b].reshape(3,3)
        R0=R_(idx[0]); ang=lambda Rr: np.degrees(np.arccos(np.clip((np.trace(R0.T@Rr)-1)/2,-1,1)))
        a_end=ang(R_(idx[-1])); S[(n+1,o['source'],o['destination'],o['family'][:8])].append(a_end)
        if n==6:
            # also extract (pull-out) and lift before carry
            pre=np.where((oi==n)&np.isin(ph,['lift','extract']))[0]
            cr=[(float(tm[i]-tm[idx[0]]),ang(R_(i))) for i in idx[::10]]
            first=next((x for x in cr if x[1]>30),None)
            T.append((f.split('gh-')[1][:10],o['accepted'],round(a_end,1),first,round(float(tm[idx[-1]]-tm[idx[0]]),1)))
for k in sorted(S): v=np.array(S[k]); print('part %2d S%02d->D%02d %s carry rotation median %5.1f deg, >45 deg in %d/%d'%(*k,np.median(v),(v>45).sum(),len(v)))
print('part 7: (order, accepted, end deg, (s into carry, deg) first >30 deg, carry s)'); [print(x) for x in T]
