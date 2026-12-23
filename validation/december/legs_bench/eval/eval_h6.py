# NOT REVIEWED YET. Evaluation with simulator truth, never part of the robot's control. Local paths are arguments or
# environment variables (see --help). Prints numbers only; writes no files.
"""Independent evaluation of the H take-over bench runs (S0-16a3_bench_H6_v1.txt). Rows from 1 on. usage: eval_h6.py FILE.npz ..."""
import sys, os, numpy as np
from scipy.spatial.transform import Rotation as R
import os
def need(k):
    v = os.environ.get(k)
    if v is None or v == '':
        sys.exit('missing environment variable %s: see the usage (--help)' % k)
    return v
USAGE = """Usage: python -B eval_h6.py FILE.npz [FILE2.npz ...]
Independent evaluation of the take-over bench runs (limits: body turn below 0.5 deg, sole edge 10 mm, feet load above 50 N)."""
if len(sys.argv) < 2 or sys.argv[1] in ('-h', '--help'):
    print(USAGE)
    print('ended: no evaluation (give the arguments shown above)' if len(sys.argv) < 2 else 'ended: help shown')
    sys.exit(0 if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help') else 2)
for f in sys.argv[1:]:
    z = np.load(f, allow_pickle=True); t = np.array(z['t'], float); t = t - t[0]; q = np.array(z['qpos'], float); e = np.array(z['edge_mm'], float); fz = np.array(z['fz'], float); r = slice(1, None)
    a = np.degrees((R.from_quat(q[0][[4, 5, 6, 3]]).inv() * R.from_quat(q[:, [4, 5, 6, 3]])).magnitude()); p = 1e3 * np.linalg.norm(q[:, :3] - q[0, :3], axis=1); w = t >= 2.5
    ok = a[r].max() < .5 and e[r].min() >= 10 and fz[r].min() > 50 and t[-1] >= 2.99 and np.isfinite(q).all()
    print('%s %s | turn max %.3f deg at %.2f s, end %.3f | margin min L %.1f R %.1f mm (at %.2f, %.2f s) | load min %.0f N | pelvis max %.1f mm | last 0.5 s: turn change %.3f deg, pelvis %.2f mm | robot-rack %.2f part-rack %.2f | row 0 edge %s | end %.2f s' % (
        os.path.basename(f), 'PASSED' if ok else 'NOT PASSED', a[r].max(), t[r][a[r].argmax()], a[-1], e[r, 0].min(), e[r, 1].min(), t[r][e[r, 0].argmin()], t[r][e[r, 1].argmin()], fz[r].min(), p.max(), np.ptp(a[w]), np.ptp(p[w]), z['robot_rack_N'].max(), z['part_rack_N'].max(), np.round(e[0], 1), t[-1]))
