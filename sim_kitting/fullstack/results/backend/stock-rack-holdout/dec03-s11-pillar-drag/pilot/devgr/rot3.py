"""Dev, post hoc: S01 runs (seeds 461-466) gh/gq guard and gr pilot: in-hand rotation at carry end and at insert start
(site grasp_center v active part, relative to end of close), and grasp-frame offset of the part (mm) at insert."""
import json,numpy as np,mujoco,collections
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for c,pat in (('posture3-gh','guard-s1'),('uniformleg-gq','guard-s1'),('pathleg-gr','pilot-s1')):
    for s in range(461,467):
        f=R+f'stock-{c}-{pat}-{s}-head-wrist-rgbd-lane'; o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
        t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); q=t['qpos']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
        ap=np.array([str(v) for v in t['active_part']]); b=m.body(collections.Counter(ap).most_common(1)[0][0]).id
        def rel(i):
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); Rs=d.site_xmat[sid].reshape(3,3)
            return Rs.T@d.xmat[b].reshape(3,3), Rs.T@(d.xpos[b]-d.site_xpos[sid])
        cl=np.where(ph=='close')[0][-1]; r0,p0=rel(cl)
        out=[]
        for P in ('carry','insert'):
            k=np.where(ph==P)[0]
            if not len(k): out.append(P+' -'); continue
            i=k[-1] if P=='carry' else k[0]; r,p=rel(i)
            a=np.degrees(np.arccos(np.clip((np.trace(r0.T@r)-1)/2,-1,1)))
            out.append('%s rot %4.1f shift %4.1f mm'%(P,a,1000*np.linalg.norm(p-p0)))
        print(c[:13],s,'ok ' if o['accepted'] else 'LOST',' | '.join(out),o['stop'][:22])
