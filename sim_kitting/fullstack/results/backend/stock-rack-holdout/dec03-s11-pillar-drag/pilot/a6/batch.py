"""gh S11 seeds 501-512, Amendment 6 batch v diagnostic rerun: per seed, in-hand rotation (v end of close) at end of
lift and end of extract and end of carry; pelvis pose (source-local) at carry start; carry-start time. Scorer-side."""
import json,numpy as np,mujoco,collections
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=collections.defaultdict(list)
for s in range(501,513):
    for lab in ('a6-s11','diag-s11'):
        f=R+f'stock-posture3-gh-{lab}-{s}-head-wrist-rgbd-lane'
        o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
        t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); q=t['qpos']; tm=t['time']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
        ap=np.array([str(v) for v in t['active_part']]); b=m.body(collections.Counter(ap).most_common(1)[0][0]).id
        def rel(i):
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return d.site_xmat[sid].reshape(3,3).T@d.xmat[b].reshape(3,3)
        ang=lambda A,B: np.degrees(np.arccos(np.clip((np.trace(A.T@B)-1)/2,-1,1)))
        cl=np.where(ph=='close')[0][-1]; r0=rel(cl); out=[]
        for P in ('lift','extract','carry'):
            k=np.where(ph==P)[0]; out.append('%3.0f'%ang(r0,rel(k[-1])) if len(k) else '  -')
        ca=np.where(ph=='carry')[0]; p=C.local('source',q[ca[0],:3]) if len(ca) else [np.nan]*3
        yaw=np.degrees(2*np.arctan2(q[ca[0],6],q[ca[0],3])) if len(ca) else np.nan
        print(s,lab[:4],'ok ' if o['accepted'] else 'LOST','rot lift/extract/carry-end',' '.join(out),'| carry start t %.1f pelvis x%+.3f y%+.3f yaw%+5.1f'%(tm[ca[0]] if len(ca) else np.nan,p[0],p[1],yaw))
