"""Checker on the smooth timed spline samples (joined_k18s1_e4 entry route). Release rule for samples past row 65 of 78
(knot >= 66). Also reports the wrist position deviation from the row polyline in mm (chord-parameter match)."""
import os, sys, json, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
z = np.load('joined_k18s1_e4.npz'); P = z['path']; base = np.array(z['base'], float); kn = z['knot']
sm = np.load(ARGV[1]); Q = sm['q']; t = sm['t']; sf = sm['s']
seg = np.max(np.abs(np.diff(P[:, :9], axis=0)), axis=1); sch = np.r_[0.0, np.cumsum(seg)]
chk = Checker(base, -0.20); chk.finger = None; chk.frozen_pose = None; chk.part_offset = None; chk.hand_part_check = False
bad = []; wdev = []
for i, q in enumerate(Q):
    idx = int(np.searchsorted(sch, sf[i], side='right') - 1); idx = min(max(idx, 0), len(P) - 2)
    chk.release = bool(kn[idx] >= 66) if idx < len(kn) else True
    ok, reason = chk.check(q[:9])
    if not ok: bad.append((i, round(float(t[i]), 3), str(reason)[:100]))
    # wrist deviation: linear interpolation of rows at the same chord parameter
    lin = np.array([np.interp(sf[i], sch, P[:, j]) for j in range(9)])
    chk.set_state(q[:9]); w_spline = D2.xpos[WRIST_BODY].copy()
    chk.set_state(lin); w_lin = D2.xpos[WRIST_BODY].copy()
    wdev.append(float(np.linalg.norm(w_spline - w_lin)) * 1e3)
out = dict(samples=len(Q), invalid=len(bad), first_invalid=bad[:5], wrist_dev_max_mm=round(max(wdev), 3), wrist_dev_p99_mm=round(float(np.percentile(wdev, 99)), 3))
json.dump(out, open(ARGV[2], 'w'), indent=1, default=str)
print(json.dumps({k: out[k] for k in ('samples', 'invalid', 'wrist_dev_max_mm')}), flush=True)
