"""2 kg disclosure readout: per arm and source, placed unaided, stops, the phase in which the part was last held
(lost_phase from trajectory: first phase after grasp where the part is no longer within 6 cm of the hand), drops,
max pelvis tilt (deg), carry duration. Scorer-side."""
import json,numpy as np,mujoco,collections,statistics as st,glob
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for c in ('posture3-gh','payload2kg-pm'):
    for K in (1,2,3):
        rows=[]
        for f in sorted(glob.glob(R+f'stock-{c}-mass-s{K}-*-lane')):
            try: o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
            except FileNotFoundError: continue
            t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); q=t['qpos']; tm=t['time']
            m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
            ap=np.array([str(v) for v in t['active_part']]); b=m.body(collections.Counter(ap).most_common(1)[0][0]).id
            cl=np.where(ph=='close')[0]; lost=None
            if len(cl):
                for i in range(cl[-1],len(q),10):
                    d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
                    if np.linalg.norm(d.xpos[b]-d.site_xpos[sid])>.06: lost=ph[i]; break
            up=np.array([1-2*(q[:,4]**2+q[:,5]**2)]); tilt=float(np.degrees(np.arccos(np.clip(up.min(),-1,1))))
            ca=np.where(ph=='carry')[0]
            rows.append(dict(seed=f.split('-head')[0][-3:],placed=bool(o['accepted'] and not (o.get('robot_requested_help') or o.get('operator_intervention'))),stop=o['stop'],lost=lost,tilt=tilt,
                             carry=float(tm[ca[-1]]-tm[ca[0]]) if len(ca) else None,last_phase=str(ph[-1])))
        if not rows: continue
        cd=[r['carry'] for r in rows if r['carry']]
        print(f"{c} S{K:02d}: placed {sum(r['placed'] for r in rows)}/{len(rows)}; stops {dict(collections.Counter(r['stop'] for r in rows))}; part left the hand in {dict(collections.Counter(r['lost'] for r in rows))}; max tilt median {st.median([r['tilt'] for r in rows]):.0f} deg; carry median {st.median(cd) if cd else float('nan'):.1f} s")
