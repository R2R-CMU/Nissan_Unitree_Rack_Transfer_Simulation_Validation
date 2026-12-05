"""Amendment 4 readout: S11 lanes seeds 431-454, gh v gq. Per run: placed, stop, rotation of the held pillar in the
grasp frame (site grasp_center, active part) at the last carry sample relative to the end of 'close' (as trace7), carry duration, whether the run
stopped or the robot fell between carry start and the pose leaving y<1.10. Scorer-side."""
import json,numpy as np,mujoco,statistics as st
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
def rot(m,d,q,i,b,sid):
    d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
    return d.site_xmat[sid].reshape(3,3).T@d.xmat[b].reshape(3,3)
res={}
for c in ('posture3-gh','uniformleg-gq'):
    rows=[]
    for s in range(431,455):
        f=R+f'stock-{c}-s11lane-{s}-head-wrist-rgbd-lane'
        o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
        t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); q=t['qpos']; tm=t['time']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
        ap=np.array([str(v) for v in t['active_part']]); import collections
        b=m.body(collections.Counter(ap).most_common(1)[0][0]).id; hand=m.site('grasp_center').id
        cl=np.where(ph=='close')[0]; ca=np.where(ph=='carry')[0]
        ang=None; dur=None; dep_stop=False
        if len(cl) and len(ca):
            r0=rot(m,d,q,cl[-1],b,hand); r1=rot(m,d,q,ca[-1],b,hand)
            ang=float(np.degrees(np.arccos(np.clip((np.trace(r0.T@r1)-1)/2,-1,1)))); dur=float(tm[ca[-1]]-tm[ca[0]])
            dep=ca[q[ca,1]<1.10]
            # stopped or fell during departure: carry ended while still short of y 1.10, or pelvis below 0.5 m there
            dep_stop=bool(q[ca[-1],1]<1.10 and ph[min(ca[-1]+1,len(ph)-1)]!='orient_payload') or bool(len(dep) and q[dep,2].min()<.5)
        rows.append(dict(seed=s,placed=bool(o['accepted'] and not (o.get('robot_requested_help') or o.get('operator_intervention'))),stop=o['stop'],ang=ang,carry=dur,dep_stop=dep_stop,next=str(ph[min(ca[-1]+1,len(ph)-1)]) if len(ca) else None))
    res[c]=rows
json.dump(res,open('confirm.json','w'),indent=1)
for c,rows in res.items():
    a=[r for r in rows if r['ang'] is not None]
    over=sum(r['ang']>45 for r in a); pl=sum(r['placed'] for r in rows); under=[r for r in a if r['ang']<=45]
    print(f"{c}: placed {pl}/24; rotation>45 {over}/{len(a)}; placed among <=45: {sum(r['placed'] for r in under)}/{len(under)}; departure stop/fall {sum(r['dep_stop'] for r in rows)}; carry median {st.median([r['carry'] for r in a]):.1f} s")
    for r in rows: print('  ',r['seed'],'ok ' if r['placed'] else 'FAIL',r['stop'],'%.0f'%r['ang'] if r['ang'] is not None else '-', r['next'], 'DEP' if r['dep_stop'] else '')
