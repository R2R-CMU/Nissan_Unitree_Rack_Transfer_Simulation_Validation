"""Back doors, adopted controller: part pose relative to the right wrist (in-hand pose) at the start of lower and of
open, and which axis the tilt at open is about (in the reference pocket frame). Scorer-side."""
import json, glob, collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
def qmat(q):
    w,x,y,z=q; return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def rotvec(M):
    a=np.arccos(np.clip((np.trace(M)-1)/2,-1,1))
    if a<1e-6: return np.zeros(3)
    return a/(2*np.sin(a))*np.array([M[2,1]-M[1,2],M[0,2]-M[2,0],M[1,0]-M[0,1]])
rows=[]
for f in sorted(glob.glob(R+'stock-posture3-gh-*-head-wrist-rgbd-shipment')):
    sc=json.load(open(f+'/onboard-score.json')); t=np.load(f+'/trajectory.npz',allow_pickle=True)
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); w=m.body('right_wrist_yaw_link').id
    adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    tm=t['time']; q=t['qpos']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; ap=np.array([str(v) for v in t['active_part']])
    for n,o in enumerate(sc['by_order']):
        if o['family']!='back_door_finisher' or not o['attempted']: continue
        idx=np.where(oi==n)[0]; part=collections.Counter(ap[idx]).most_common(1)[0][0]; a=adr[part]
        r=dict(run=f.split('/')[-1][18:28],n=n,src=o['source'],dest=o['destination'],acc=bool(o['accepted']),drop=bool(o['drop']))
        for p in ('carry','lower','open'):
            k=idx[ph[idx]==p]
            if not len(k): continue
            i=int(k[0]); d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
            Rw=d.xmat[w].reshape(3,3); Rp=qmat(q[i,a+3:a+7])
            r[p+'_inhand_R']=(Rw.T@Rp).tolist(); r[p+'_inhand_p']=(Rw.T@(q[i,a:a+3]-d.xpos[w])).tolist(); r[p+'_Rp']=Rp.tolist()
        k=idx[ph[idx]=='open']; r['final_Rp']=qmat(q[-1,a+3:a+7]).tolist(); r['final_z']=float(q[-1,a+2])
        rows.append(r)
json.dump(rows,open('grip.json','w'))
# reference in-hand pose: mean over accepted at carry start
def mean_rot(Ms):
    U,_,Vt=np.linalg.svd(sum(Ms)); return U@Vt
ref=mean_rot([np.array(r['carry_inhand_R']) for r in rows if r['acc'] and 'carry_inhand_R' in r])
refp=np.mean([r['carry_inhand_p'] for r in rows if r['acc'] and 'carry_inhand_p' in r],axis=0)
print('in-hand deviation from the mean accepted in-hand pose (deg, mm) at carry start / lower / open')
for s in sorted({r['src'] for r in rows}):
    for acc in (True,False):
        L=[r for r in rows if r['src']==s and r['acc']==acc]
        if not L: continue
        out=[]
        for p in ('carry','lower','open'):
            v=[np.degrees(np.linalg.norm(rotvec(ref.T@np.array(r[p+'_inhand_R'])))) for r in L if p+'_inhand_R' in r]
            dp=[1000*np.linalg.norm(np.array(r[p+'_inhand_p'])-refp) for r in L if p+'_inhand_p' in r]
            out.append('%s %4.1f deg %4.0f mm'%(p[:5],np.median(v),np.median(dp)) if v else p+' -')
        print('S%02d->D%02d %-6s n=%2d  '%(s,L[0]['dest'],'seated' if acc else 'lost',len(L))+' | '.join(out))
