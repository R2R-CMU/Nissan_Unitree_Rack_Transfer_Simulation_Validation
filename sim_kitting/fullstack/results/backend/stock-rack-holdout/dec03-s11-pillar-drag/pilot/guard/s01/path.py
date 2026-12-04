"""S01 guard: pelvis world x and heading (deg) when the truth pelvis passes world y = 0.6, 1.10, 1.30, 1.40 in carry,
and carry-end world (x,y), per arm. Scorer-side."""
import numpy as np
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for c in ('posture3-gh','uniformleg-gq'):
    for s in range(461,467):
        t=np.load(R+f'stock-{c}-guard-s1-{s}-head-wrist-rgbd-lane/trajectory.npz',allow_pickle=True)
        ph=np.array([str(v) for v in t['phase']]); q=t['qpos']; tm=t['time']; ca=np.where(ph=='carry')[0]
        yaw=lambda j: np.degrees(2*np.arctan2(q[j,6],q[j,3]))
        out=[]
        for Y in (0.6,1.10,1.30,1.40):
            k=ca[q[ca,1]>=Y]
            out.append('y%.2f x%+.3f h%+4.0f t%4.1f'%(Y,q[k[0],0],yaw(k[0]),tm[k[0]]-tm[ca[0]]) if len(k) else 'y%.2f -'%Y)
        e=ca[-1]; print(c[:13],s,' | '.join(out),'| end x%+.3f y%+.3f h%+4.0f'%(q[e,0],q[e,1],yaw(e)))
