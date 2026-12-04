"""Scorer-side: for parts that ended with source_observation_missing, was the part still in its source pocket,
where was the robot relative to its docking point when it gave up, and how long had it been in walk_to_source?"""
import json,sys,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
H='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
rows=[]
for st in sys.argv[1:]:
    p=json.load(open(H+st+'/protocol.json'))
    for arm,co in p['arms'].items():
        for k in p['cases']:
            f=R+f"{co}-{k['seed']}-head-wrist-rgbd-shipment"
            try: sc=json.load(open(f+'/onboard-score.json'))
            except Exception: continue
            tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']; t=tr['time']
            m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
            for n,o in enumerate(sc['by_order']):
                if not o['attempted']: continue
                idx=np.where(oi==n)[0]; w=idx[ph[idx]=='walk_to_source']
                if not len(w): continue
                b=m.body('part_%02d'%o['source']).id
                d.qpos[:]=q[0]; mujoco.mj_kinematics(m,d); p0=d.xpos[b].copy()
                d.qpos[:]=q[w[-1]]; mujoco.mj_kinematics(m,d); p1=d.xpos[b].copy(); pel=q[w[-1],:3].copy()
                yaw=np.arctan2(2*(q[w[-1],3]*q[w[-1],6]+q[w[-1],4]*q[w[-1],5]),1-2*(q[w[-1],5]**2+q[w[-1],6]**2))
                bearing=np.arctan2(p1[1]-pel[1],p1[0]-pel[0]); off=np.degrees((bearing-yaw+np.pi)%(2*np.pi)-np.pi)
                rows.append(dict(miss=o['stop'].startswith('source_observation_missing'),fam=o['family'][:9],src=o['source'],n=n+1,moved=np.linalg.norm(p1-p0)*1000,dur=t[w[-1]]-t[w[0]],dist=np.linalg.norm(p1[:2]-pel[:2]),off=off,prev=sc['by_order'][n-1]['stop'][:22] if n else 'start'))
for miss in (True,False):
    r=[x for x in rows if x['miss']==miss]
    print('source_observation_missing' if miss else 'part was found','n=%d'%len(r),'| part moved from its start pose: median %.0f mm, over 30 mm: %d'%(np.median([x['moved'] for x in r]),sum(x['moved']>30 for x in r)),'| time in walk_to_source median %.1f s (quartiles %.1f-%.1f)'%(np.median([x['dur'] for x in r]),*np.percentile([x['dur'] for x in r],[25,75])),'| robot-to-part distance at the end %.2f m (%.2f-%.2f)'%(np.median([x['dist'] for x in r]),*np.percentile([x['dist'] for x in r],[25,75])),'| part bearing off robot heading %.0f deg (%.0f to %.0f)'%(np.median([x['off'] for x in r]),*np.percentile([x['off'] for x in r],[25,75])))
r=[x for x in rows if x['miss']]
print('by source cell',sorted(collections.Counter('S%02d'%x['src'] for x in r).items())); print('by position in order',sorted(collections.Counter(x['n'] for x in r).items())); print('previous part ended',collections.Counter(x['prev'] for x in r).most_common(6))
tot=collections.Counter('S%02d'%x['src'] for x in rows); print('attempts by source cell',sorted(tot.items()))
