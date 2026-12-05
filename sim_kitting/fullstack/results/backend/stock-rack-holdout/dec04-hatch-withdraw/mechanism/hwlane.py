"""Withdraw readout on adopted-controller single transfers already on disk (any label): per run that reached withdraw,
finger/wrist on the part on the last 'open' tick, any contact in withdraw, part displacement in withdraw, outcome.
Usage: hwlane.py <family: hatch|backdoor>. Scorer-side."""
import json,glob,numpy as np,mujoco,collections,sys
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
src={'hatch':(3,6,9,12,15),'backdoor':(1,4,7,10,13)}[sys.argv[1]]
rows=[]
for f in sorted(glob.glob(R+'stock-posture3-gh-*-lane')):
    try: o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
    except Exception: continue
    if o.get('source') not in src: continue
    t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); q=t['qpos']
    op=np.where(ph=='open')[0]; wd=np.where(ph=='withdraw')[0]
    if not len(op) or not len(wd): continue
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
    ap=np.array([str(v) for v in t['active_part']]); b=m.body(collections.Counter(ap).most_common(1)[0][0]).id; root=m.body_rootid[m.jnt_bodyid[0]]
    def st(i):
        d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
        hit=any(b in (m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]) and m.body_rootid[m.geom_bodyid[c.geom1] if m.geom_bodyid[c.geom2]==b else m.geom_bodyid[c.geom2]]==root for c in d.contact[:d.ncon])
        return d.xpos[b].copy(),hit
    p0,last=st(op[-1]); anyw=any(st(i)[1] for i in wd[::4]); p1,_=st(wd[-1])
    rows.append(dict(run=f.split('/')[-1],ok=bool(o['accepted'] and not (o.get('robot_requested_help') or o.get('operator_intervention'))),last=last,anyw=anyw,disp=1000*float(np.linalg.norm(p1-p0)),stop=o['stop']))
json.dump(rows,open(f'lane-{sys.argv[1]}.json','w'),indent=1)
for k in (True,False):
    s=[r for r in rows if r['ok']==k]
    if s: print(sys.argv[1],'PLACED' if k else 'LOST','n=%d: on part at last open %d; contact in withdraw %d; moved >20 mm %d; fell (>0.8 m) %d'%(len(s),sum(r['last'] for r in s),sum(r['anyw'] for r in s),sum(r['disp']>20 for r in s),sum(r['disp']>800 for r in s)))
