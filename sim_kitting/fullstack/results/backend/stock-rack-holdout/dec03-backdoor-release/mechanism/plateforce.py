"""Per placement (as perplace.py): lateral (rack y) contact force on the door from the V plates (dunnage), and from
anything else in the rack, integrated over lowering start -> hand-open, from CPU mj_forward on recorded qpos/qvel/ctrl
(an approximation of the GPU solver's forces). Compared with the true hand's lateral change. Scorer-side."""
import json,glob,sys,collections,numpy as np,mujoco
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
P={(r['run'],r['order']):r for r in json.load(open('perplace.json'))}
Rk=C.rz(C.YAW['target']); out=[]
for run in sorted({k[0] for k in P}):
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']; V=t['qvel']; U=t['ctrl']; ap=np.array([str(v) for v in t['active_part']]); oi=t['order_index']; ph=np.array([str(v) for v in t['phase']])
    m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m); f6=np.zeros(6)
    for (r_,n),r in P.items():
        if r_!=run: continue
        part=collections.Counter(ap[oi==n]).most_common(1)[0][0]; pb=m.body(part).id
        idx=np.where((oi==n)&(ph=='lower'))[0]
        if not len(idx): continue
        i1=int(np.searchsorted(tm,tm[idx[0]]+r['dur']))
        Fp=0.;Fo=0.
        for i in range(idx[0],min(i1,len(Q))):
            d.qpos[:]=Q[i]; d.qvel[:]=V[i]; d.ctrl[:]=U[i]; mujoco.mj_forward(m,d)
            for k,c in enumerate(d.contact[:d.ncon]):
                b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
                if pb not in (b1,b2): continue
                other=c.geom2 if b1==pb else c.geom1
                mujoco.mj_contactForce(m,d,k,f6); fw=c.frame.reshape(3,3).T@f6[:3]   # world force on geom2 from geom1? sign below
                if b1==pb: fw=-fw   # contact force acts on geom2 (+), so on the door when door is geom1 it is negative
                fy=(fw@Rk)[1]*.02
                if 'dunnage' in m.geom(other).name: Fp+=fy
                elif m.body_rootid[m.geom_bodyid[other]]!=m.body_rootid[m.jnt_bodyid[0]]: Fo+=fy
        out.append(dict(**r,plate_Ns=Fp,other_Ns=Fo))
json.dump(out,open('plateforce.json','w'),indent=0)
A=np.array([[o['dh'],o['plate_Ns'],o['other_Ns'],o['h1goal']] for o in out])
print('n',len(A),'corr(hand lateral change, plate lateral impulse) %.2f; with other-rack impulse %.2f'%(np.corrcoef(A[:,0],A[:,1])[0,1],np.corrcoef(A[:,0],A[:,2])[0,1]))
for kind in ('order','lane'):
    for acc in (True,False):
        S=[o for o in out if o['kind']==kind and o['acc']==acc and o['dest'] in (1,3)]
        if S: print(kind,'D1/3','seated' if acc else 'lost',len(S),'median plate lateral impulse %+.2f N s, hand change %+.1f mm'%(np.median([o['plate_Ns'] for o in S]),np.median([o['dh'] for o in S])))
