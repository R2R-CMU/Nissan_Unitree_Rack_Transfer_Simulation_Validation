"""Amendment 6 readout (registered before the runs): gh v gr. S11 seeds 501-524; guard S01,S12,S08,S04,S15 seeds
531-542. Per run: placed unaided, stop, in-hand rotation at the last carry sample v end of close (site grasp_center,
active part), carry duration, stop or fall during the departure (carry ended short of y 1.10 without going on to
orient_payload/preinsert, or pelvis below 0.5 m there). Scorer-side; prints the registered criteria."""
import json,numpy as np,mujoco,statistics as st,collections,os
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
SETS={11:range(501,525)}; SETS.update({k:range(531,543) for k in (1,12,8,4,15)})
def one(f):
    o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
    t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); q=t['qpos']; tm=t['time']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
    ap=np.array([str(v) for v in t['active_part']]); b=m.body(collections.Counter(ap).most_common(1)[0][0]).id
    def rel(i):
        d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return d.site_xmat[sid].reshape(3,3).T@d.xmat[b].reshape(3,3)
    cl=np.where(ph=='close')[0]; ca=np.where(ph=='carry')[0]; ang=dur=None; dep=False
    if len(cl) and len(ca):
        r0=rel(cl[-1]); r1=rel(ca[-1]); ang=float(np.degrees(np.arccos(np.clip((np.trace(r0.T@r1)-1)/2,-1,1)))); dur=float(tm[ca[-1]]-tm[ca[0]])
        nxt=ph[min(ca[-1]+1,len(ph)-1)]; dd=ca[q[ca,1]<1.10]
        dep=bool(q[ca[-1],1]<1.10 and nxt not in ('orient_payload','preinsert')) or bool(len(dd) and q[dd,2].min()<.5)
    return dict(placed=bool(o['accepted'] and not o.get('help')),stop=o['stop'],ang=ang,carry=dur,dep=dep)
res={c:{} for c in ('posture3-gh','pathleg-gr')}; missing=[]
for c in res:
    for K,seeds in SETS.items():
        for s in seeds:
            f=R+f'stock-{c}-a6-s{K}-{s}-head-wrist-rgbd-lane'
            if not os.path.isfile(f+'/onboard-score.json'): missing.append(os.path.basename(f)); continue
            res[c][f'{K}-{s}']=dict(source=K,seed=s,**one(f))
json.dump(res,open('a6.json','w'),indent=1)
if missing: print('MISSING',len(missing),missing[:4])
def sel(c,K): return [r for r in res[c].values() if r['source']==K]
g,r=sel('posture3-gh',11),sel('pathleg-gr',11)
over=lambda rs:sum((x['ang'] or 0)>45 for x in rs); pl=lambda rs:sum(x['placed'] for x in rs); dep=lambda rs:sum(x['dep'] for x in rs)
med=lambda rs:st.median([x['carry'] for x in rs if x['carry'] is not None])
print('S11 (24): placed gh %d gr %d | rotation>45 gh %d gr %d | departure stop/fall gh %d gr %d | carry median gh %.1f gr %.1f'%(pl(g),pl(r),over(g),over(r),dep(g),dep(r),med(g),med(r)))
c1=over(r)<=6 and over(g)-over(r)>=6; c2=pl(r)>=pl(g)+6
G=[x for K in (1,12,8,4,15) for x in sel('posture3-gh',K)]; Q=[x for K in (1,12,8,4,15) for x in sel('pathleg-gr',K)]
print('Guard (60): placed gh %d gr %d | departure stop/fall gh %d gr %d | carry median gh %.1f gr %.1f'%(pl(G),pl(Q),dep(G),dep(Q),med(G),med(Q)))
per=[]
for K in (1,12,8,4,15):
    a,b=sel('posture3-gh',K),sel('pathleg-gr',K); per.append(pl(b)-pl(a))
    print('  S%02d placed gh %d gr %d of 12 | rotation>45 gh %d gr %d | gr stops: %s'%(K,pl(a),pl(b),over(a),over(b),dict(collections.Counter(x['stop'] for x in b if not x['placed']))))
c3=pl(Q)>=pl(G)-4; c4=min(per)>-5; c5=dep(r)==0 and dep(Q)==0; c6=med(r)<=med(g)+3 and med(Q)<=med(G)+3
print('CRITERIA: S11 rotation %s | S11 placed %s | guard pooled %s | guard per-source %s | departure %s | carry %s'%(c1,c2,c3,c4,c5,c6))
print('ALL PASS' if all((c1,c2,c3,c4,c5,c6)) and not missing else 'NOT PASSED')
