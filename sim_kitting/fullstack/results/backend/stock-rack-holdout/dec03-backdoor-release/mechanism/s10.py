import json, glob, collections, sys
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
SRC=int(sys.argv[1]) if len(sys.argv)>1 else 10
def qmat(q):
    w,x,y,z=q; return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def ang(M): return float(np.degrees(np.arccos(np.clip((np.trace(M)-1)/2,-1,1))))
for f in sorted(glob.glob(R+'stock-posture3-gh-*-head-wrist-rgbd-shipment')):
    sc=json.load(open(f+'/onboard-score.json')); t=np.load(f+'/trajectory.npz',allow_pickle=True)
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); w=m.body('right_wrist_yaw_link').id
    adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    tm=t['time']; q=t['qpos']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; ap=np.array([str(v) for v in t['active_part']])
    for n,o in enumerate(sc['by_order']):
        if o['source']!=SRC or not o['attempted']: continue
        idx=np.where(oi==n)[0]; part=collections.Counter(ap[idx]).most_common(1)[0][0]; a=adr[part]
        k0=idx[ph[idx]=='lift']
        if not len(k0): continue
        def inhand(i):
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return d.xmat[w].reshape(3,3).T@qmat(q[i,a+3:a+7])
        R0=inhand(int(k0[0]))
        seq=[]; last=None
        for i in idx[::10]:
            if ph[i]!=last: seq.append((ph[i],[])); last=ph[i]
            seq[-1][1].append(ang(R0.T@inhand(i)))
        print('%s n%-2d %-5s '%(f.split('/')[-1][18:28],n,'OK' if o['accepted'] else 'lost')+' '.join('%s:%.0f>%.0f'%(p[:7],v[0],v[-1]) for p,v in seq if p not in ('localize','walk_to_source','reach_pre','enter','reach','close'))[:220])
