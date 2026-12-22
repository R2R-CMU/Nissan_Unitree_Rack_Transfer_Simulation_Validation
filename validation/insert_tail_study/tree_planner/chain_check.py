"""Standing test: part pose of every chain row (knot k) vs reference knot-k part pose raised by dz (z). usage: chain_check.py JOINED.npz"""
import os, sys, json, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
z = np.load(ARGV[1]); R = z['path']; sec = z['section']; kn = z['knot']; dz = z['dz']
base = pelvis_for(-0.40, 0.0, 20.0)
out = {}
worst = 0.0
for i in range(len(R)):
    if sec[i] != 'chain':
        continue
    chk = Checker(base, -0.20)
    o, _ = chk.part_pose(R[i])
    ref = PARTP[int(kn[i])][:3, 3] + np.array([0, 0, float(dz[i])])
    e = float(np.linalg.norm(o - ref) * 1e3)
    out[int(kn[i])] = round(e, 3); worst = max(worst, e)
res = dict(chain_knots=len(out), max_error_mm=round(worst, 3), within_0p5mm=bool(worst <= 0.5), per_knot_mm=out)
json.dump(res, open(ARGV[1].rsplit('.', 1)[0] + '_chaincheck.json', 'w'), indent=1)
print(json.dumps({k: v for k, v in res.items() if k != 'per_knot_mm'}), flush=True)
