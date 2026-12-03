"""In-hand displacement of every part (wrist frame), lift end -> extract end -> 2 s into carry. Scorer-side."""
import json,sys,os,numpy as np,mujoco
from multiprocessing import Pool
def one(f):
    t=np.load(f+'/trajectory.npz',allow_pickle=True); m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
    q=t['qpos']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; ap=np.array([str(v) for v in t['active_part']]); tm=t['time']
    hb=m.body('right_wrist_yaw_link').id
    adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    sc=json.load(open(f+'/onboard-score.json')); out=[]
    for n,o in enumerate(sc['by_order']):
        idx=np.where(oi==n)[0]
        if not o['attempted'] or not len(idx): continue
        a=adr[max(set(ap[idx]),key=list(ap[idx]).count)]; P=ph[idx]
        def rel(i):
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
            return d.xmat[hb].reshape(3,3).T@(q[i,a:a+3]-d.xpos[hb])
        def last(p):
            w=np.where(P==p)[0]; return idx[w[-1]] if len(w) else None
        def first(p):
            w=np.where(P==p)[0]; return idx[w[0]] if len(w) else None
        cl=last('close'); li=last('lift'); ex=last('extract'); c0=first('carry')
        if cl is None or li is None: continue
        r0=rel(cl); res=dict(run=os.path.basename(f),n=n,source=o['source'],family=o['family'],stop=o['stop'],ok=bool(o['accepted'] and not o.get('robot_requested_help')))
        res['lift_mm']=float(np.linalg.norm(rel(li)-r0)*1000)
        if ex is not None: res['extract_mm']=float(np.linalg.norm(rel(ex)-r0)*1000)
        if c0 is not None:
            j=np.searchsorted(tm,tm[c0]+2.0)
            if j<len(tm) and oi[j]==n and ph[j]=='carry': res['carry2s_mm']=float(np.linalg.norm(rel(j)-r0)*1000)
        out.append(res)
    return out
if __name__=='__main__':
    with Pool(4) as p: rows=sum(p.map(one,sys.argv[2:]),[])
    json.dump(rows,open(sys.argv[1],'w')); print(len(rows))
