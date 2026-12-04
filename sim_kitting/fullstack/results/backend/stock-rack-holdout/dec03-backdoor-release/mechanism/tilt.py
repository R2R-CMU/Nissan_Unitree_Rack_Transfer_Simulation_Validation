"""When does a back door placed in the top destination row become tilted? Scorer-side (truth from trajectory.npz).
Reference: per destination pocket, the mean orientation of back doors the scorer accepted there (world frame).
Tilt = rotation angle from that reference, at the start of insert, lower, open, withdraw, at the end of withdraw,
3 s later, and at the end of the run."""
import json, glob, collections, sys
import numpy as np, mujoco
R = '/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
def qmat(q):
    w,x,y,z=q; return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def ang(a,b): return float(np.degrees(np.arccos(np.clip((np.trace(a.T@b)-1)/2,-1,1))))
rows=[]
for f in sorted(glob.glob(R+'stock-posture3-gh-*-head-wrist-rgbd-shipment')):
    sc=json.load(open(f+'/onboard-score.json')); t=np.load(f+'/trajectory.npz',allow_pickle=True)
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml')
    adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    tm=t['time']; q=t['qpos']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; ap=np.array([str(v) for v in t['active_part']])
    for n,o in enumerate(sc['by_order']):
        if o['family']!='back_door_finisher' or not o['attempted']: continue
        idx=np.where(oi==n)[0]
        if not len(idx): continue
        part=collections.Counter(ap[idx]).most_common(1)[0][0]; a=adr[part]
        mark={}
        for p in ('insert','lower','open','withdraw'):
            k=idx[ph[idx]==p]
            if len(k): mark[p]=int(k[0])
        if 'withdraw' in mark:
            k=idx[(ph[idx]=='withdraw')]; mark['after_withdraw']=int(k[-1])+1 if k[-1]+1<len(tm) else int(k[-1])
            mark['plus3s']=int(min(np.searchsorted(tm,tm[mark['after_withdraw']]+3),len(tm)-1))
        mark['end']=len(tm)-1
        rows.append(dict(run=f.split('/')[-1][18:28],n=n,dest=o['destination'],src=o['source'],acc=bool(o['accepted']),
                         rel=bool(o.get('physically_released')),drop=bool(o['drop']),stop=o['stop'],ang_err=o.get('angular_error_deg'),
                         R={k:qmat(q[i,a+3:a+7]).tolist() for k,i in mark.items()},
                         z={k:float(q[i,a+2]) for k,i in mark.items()},
                         xy={k:q[i,a:a+2].tolist() for k,i in mark.items()}))
ref={}
for d in sorted({r['dest'] for r in rows}):
    acc=[np.array(r['R']['end']) for r in rows if r['dest']==d and r['acc']]
    if acc:
        M=sum(acc); U,_,Vt=np.linalg.svd(M); ref[d]=U@Vt
keys=['insert','lower','open','withdraw','after_withdraw','plus3s','end']
out=[]
print('%-11s %-3s %-4s %-5s %-30s'%('run','n','dest','acc','stop')+''.join('%9s'%k[:9] for k in keys))
for r in rows:
    if r['dest'] not in ref: continue
    tl={k:ang(np.array(r['R'][k]),ref[r['dest']]) for k in keys if k in r['R']}
    r['tilt']=tl; out.append(r)
    print('%-11s %-3d %-4s %-5s %-30s'%(r['run'],r['n'],r['dest'],r['acc'],str(r['stop'])[:30])+''.join('%9.0f'%tl[k] if k in tl else '%9s'%'-' for k in keys))
json.dump([{k:v for k,v in r.items() if k!='R'} for r in out],open('tilt.json','w'))
