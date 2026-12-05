"""Amendment 5 guard readout: sources 1,5,8,12,15 x seeds 461-466, gh v gq. Per run: placed unaided, stop, rotation
in hand at carry end (site grasp_center v active part, end of close to last carry sample), carry duration, stop or
fall during the departure (carry ended short of y 1.10 without going on to orient_payload, or pelvis < 0.5 m there)."""
import json,numpy as np,mujoco,statistics as st,collections
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
def rot(m,d,q,i,b,sid):
    d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
    return d.site_xmat[sid].reshape(3,3).T@d.xmat[b].reshape(3,3)
res=collections.defaultdict(dict)
for c in ('posture3-gh','uniformleg-gq'):
    for K in (1,5,8,12,15):
        rows=[]
        for s in range(461,467):
            f=R+f'stock-{c}-guard-s{K}-{s}-head-wrist-rgbd-lane'
            o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
            t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); q=t['qpos']; tm=t['time']
            m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
            ap=np.array([str(v) for v in t['active_part']]); b=m.body(collections.Counter(ap).most_common(1)[0][0]).id; sid=m.site('grasp_center').id
            cl=np.where(ph=='close')[0]; ca=np.where(ph=='carry')[0]; ang=dur=None; dep=False
            if len(cl) and len(ca):
                r0=rot(m,d,q,cl[-1],b,sid); r1=rot(m,d,q,ca[-1],b,sid)
                ang=float(np.degrees(np.arccos(np.clip((np.trace(r0.T@r1)-1)/2,-1,1)))); dur=float(tm[ca[-1]]-tm[ca[0]])
                nxt=ph[min(ca[-1]+1,len(ph)-1)]; dd=ca[q[ca,1]<1.10]
                dep=bool(q[ca[-1],1]<1.10 and nxt!='orient_payload') or bool(len(dd) and q[dd,2].min()<.5)
            rows.append(dict(seed=s,placed=bool(o['accepted'] and not (o.get('robot_requested_help') or o.get('operator_intervention'))),stop=o['stop'],ang=ang,carry=dur,dep_stop=dep))
        res[c][K]=rows
json.dump(res,open('guard.json','w'),indent=1)
tot={}
for c in res:
    tot[c]=sum(r['placed'] for K in res[c] for r in res[c][K])
    cd=[r['carry'] for K in res[c] for r in res[c][K] if r['carry'] is not None]
    print(f"{c}: placed {tot[c]}/30; departure stop/fall {sum(r['dep_stop'] for K in res[c] for r in res[c][K])}; carry median {st.median(cd):.1f} s")
for K in (1,5,8,12,15):
    a,b=res['posture3-gh'][K],res['uniformleg-gq'][K]
    f=lambda rs:'placed %d/6, >45 deg %d, stops %s'%(sum(r['placed'] for r in rs),sum((r['ang'] or 0)>45 for r in rs),','.join(sorted({r['stop'] for r in rs if not r['placed']})) or '-')
    print(f'S{K:02d}  gh: {f(a)}  |  gq: {f(b)}')
