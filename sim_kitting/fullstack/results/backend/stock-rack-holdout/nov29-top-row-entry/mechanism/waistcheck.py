import json,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
H='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
res=collections.defaultdict(list)
for st in ('dec01-orders-upright-torso','dec01-orders-bounded-insert'):
    p=json.load(open(H+st+'/protocol.json'))
    for arm,co in p['arms'].items():
        for k in p['cases'][:5]:
            f=R+f"{co}-{k['seed']}-head-wrist-rgbd-shipment"
            try: sc=json.load(open(f+'/onboard-score.json'))
            except Exception: continue
            tr=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']; ctrl=tr['ctrl']; q=tr['qpos']
            m=mujoco.MjModel.from_xml_path(f+'/scene.xml')
            wa=[m.actuator(n).id for n in ('waist_yaw_joint','waist_roll_joint','waist_pitch_joint')]
            wq=[m.joint(n).qposadr[0] for n in ('waist_yaw_joint','waist_roll_joint','waist_pitch_joint')]
            for n,o in enumerate(sc['by_order']):
                if not o['attempted']: continue
                idx=np.where(oi==n)[0]
                c=idx[ph[idx]=='carry']; op=idx[ph[idx]=='orient_payload']
                if len(c)>60 and len(op)>60:
                    endc=np.degrees(q[c[-1]][wq]); mid=np.degrees(q[op[min(len(op)-1,100)]][wq])
                    # how much the waist moves during the first 2 s of the wrist turn
                    res[co.replace('stock-',''),o['family'][:9]].append((np.abs(endc).max(),np.abs(mid-endc).max(),o['stop'][:22]))
for k in sorted(res):
    v=res[k]; a=np.array([x[0] for x in v]); b=np.array([x[1] for x in v])
    bad=[x for x in v if x[2].startswith('orientation_not')]
    print('%-15s %-9s n=%3d | largest waist angle at end of carry: median %4.1f deg | waist moved during the first 2 s of the turn: median %4.1f deg, over 5 deg in %3d | orientation_not_reached %d, their waist movement %s'%(*k,len(v),np.median(a),np.median(b),(b>5).sum(),len(bad),[round(x[1]) for x in bad][:8]))
