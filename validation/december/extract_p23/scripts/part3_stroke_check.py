"""Free-stance check of the c80 end grip at given pulls (analysis only; UNREVIEWED).
Usage: part3_stroke_check.py PULL [PULL ...]   env as in part3_regrip_stance. Prints one JSON line per pull."""
import os, sys, json, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import part3_regrip_stance as P
arm_dock = [0.219, 0.212, -0.552, 0.068, 1.263, 0.577, 0.107]
P.set_stance(-0.347, 1.071, 0.0); P.set_part(0.0); P.mj.mj_forward(P.M, P.D)
base = P.D.qpos.copy()
for n, v in zip(P.ARM, arm_dock): base[P.JQ[n]] = v
base[P.JQ[P.WAIST]] = 0.0
for p in [float(v) for v in sys.argv[1:]]:
    t0 = time.time()
    P.set_part(p)
    xyz, R = P.grasp_wrist_pose(P.part_pose_world(p), P.C80)
    rows = P.hand_stance_scan(['TI'], xyz, R, base)
    reach = [r for r in rows if r.get('reach')]
    clo = [r for r in reach if r.get('closure')]
    clear = [r for r in clo if r['front_margin_m'] >= P.CLEAR_MIN and r['rack_min_dist_m'] >= 0 and r['rack_bad'] == 0]
    lam = [r['lambda'] for r in clo]
    print(json.dumps(dict(pull=p, wrist_x=round(float(xyz[0]), 4), stances=len(P.STANCE_GRID), reach=len(reach), closure=len(clo),
                          clear_and_collision=len(clear), lambda_min=min(lam) if lam else None, lambda_max=max(lam) if lam else None,
                          moment_pass=sum(1 for l in lam if l >= 1.0), secs=round(time.time() - t0, 1))), flush=True)
