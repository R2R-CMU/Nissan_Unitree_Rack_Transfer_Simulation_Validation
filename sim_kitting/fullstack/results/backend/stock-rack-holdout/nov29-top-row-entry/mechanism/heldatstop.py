"""Scorer-side: when an order part ends with a pre-insertion stop reason, was the part actually in the hand at that
moment (ground truth distance part-to-grasp-point), and how far was its attitude from the lift pose? Diagnosis only."""
import json,sys,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
H='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
c=collections.defaultdict(list)
for st in sys.argv[1:]:
    p=json.load(open(H+st+'/protocol.json'))
    for arm,co in p['arms'].items():
        for k in p['cases']:
            f=R+f"{co}-{k['seed']}-head-wrist-rgbd-shipment"
            try: sc=json.load(open(f+'/onboard-score.json'))
            except Exception: continue
            tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
            m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id
            for n,o in enumerate(sc['by_order']):
                if not o['attempted']: continue
                r=o['stop']
                if not any(r.startswith(x) for x in ('load_observation_missing','camera_timeout_load','orientation_not_reached','orientation_unobserved','source_observation_missing','lift_unverified')): continue
                idx=np.where(oi==n)[0]
                # last tick before the controller starts giving the part up / leaving
                w=idx[~np.isin(ph[idx],('abandon_part','return_to_aisle','hold_for_localization','finished'))]
                if not len(w): continue
                i=w[-1]; d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); b=m.body('part_%02d'%o['source']).id
                dist=np.linalg.norm(d.xpos[b]-d.site_xpos[s]); lastphase=ph[i]
                c[(r[:30],o['family'][:9])].append((dist<.12,lastphase))
for k in sorted(c):
    v=c[k]; print('%-30s %-9s n=%2d | part in the hand at that moment: %2d | last phase: %s'%(*k,len(v),sum(x[0] for x in v),dict(collections.Counter(x[1] for x in v).most_common(3))))
