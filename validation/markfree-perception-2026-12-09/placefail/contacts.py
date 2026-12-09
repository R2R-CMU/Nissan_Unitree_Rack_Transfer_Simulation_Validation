"""For failed hatch / back-door / pillar placements: which hand geoms touch the part during open and withdraw
(recorded state, mj_forward only)."""
import json, collections, numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
o=json.load(open('phases.json')); out=collections.defaultdict(collections.Counter); n=collections.Counter()
for r in o:
    if r['cls']=='accepted' and n[(r['family'],'acc')]>=12: continue
    key=(r['family'],'acc' if r['cls']=='accepted' else 'fail'); n[key]+=1
    run=f"{R}/{r['run']}"; m=mujoco.MjModel.from_xml_path(run+'/scene.xml'); d=mujoco.MjData(m)
    tr=np.load(run+'/trajectory.npz',allow_pickle=True); w=np.where(tr['order_index']==r['k'])[0]
    ap=tr['active_part'][w[0]]; part=ap if str(ap).startswith('part_') else f'part_{int(ap)+1:02d}'; pb=m.body(part).id
    for p in ('open','withdraw'):
        ii=w[tr['phase'][w]==p]
        if not len(ii): continue
        touched=set()
        for i in ii[::5]:
            d.qpos[:]=tr['qpos'][i]; mujoco.mj_forward(m,d)
            for c in d.contact[:d.ncon]:
                b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
                if pb in (b1,b2):
                    other=b2 if b1==pb else b1; nm=m.body(other).name
                    if 'hand' in nm or 'wrist' in nm: touched.add(nm.replace('right_hand_','').replace('_link',''))
        for t in touched: out[(key,p)][t]+=1
        out[(key,p)]['_any' if touched else '_none']+=1
for k in sorted(out): print(k,n[k[0]],dict(out[k].most_common(6)))
