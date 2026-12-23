# NOT REVIEWED YET. Evaluation with simulator truth, never part of the robot's control. Local paths are arguments or
# environment variables (see --help). Prints numbers only; writes no files.
"""Turning and shift of the part in the hand over time (truth, evaluation only): rotation vector and nose shift in the WORLD-like slot frame, relative to T_REF. usage: creep.py T_REF FILE@t1,t2,... ..."""
import sys, numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as R
import os
def need(k):
    v = os.environ.get(k)
    if v is None or v == '':
        sys.exit('missing environment variable %s: see the usage (--help)' % k)
    return v
USAGE = """Usage: python -B creep.py TR FILE.npz [FILE2.npz ...]
Environment: TRIM_ROOT (folder with g1_free.xml)."""
if len(sys.argv) < 3 or sys.argv[1] in ('-h', '--help'):
    print(USAGE)
    print('ended: no evaluation (give the arguments shown above)' if len(sys.argv) < 3 else 'ended: help shown')
    sys.exit(0 if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help') else 2)
m = mj.MjModel.from_xml_path(need('TRIM_ROOT') + '/g1_free.xml'); d = mj.MjData(m); p = m.body('part_S15').id; w = m.body('right_wrist_yaw_link').id
def W(z, t): i = int(np.argmin(abs(z['t'] - t))); d.qpos[:] = z['qpos'][i]; mj.mj_kinematics(m, d); Rw = d.xmat[w].reshape(3, 3).copy(); return Rw.T @ (d.xpos[p] - d.xpos[w]), Rw.T @ d.xmat[p].reshape(3, 3), Rw
Tr = float(sys.argv[1])
for a in sys.argv[2:]:
    f, ts = a.split('@'); z = np.load(f, allow_pickle=True); p0, R0, _ = W(z, Tr); print(f.split('/')[-1], 'reference %.1f s' % Tr); last = None
    for t in map(float, ts.split(',')):
        p1, R1, Rw = W(z, t); rv = Rw @ R.from_matrix(R1 @ R0.T).as_rotvec(); g = z['t']; nose = np.array([.45, 0, 0]); sh = Rw @ (p1 - p0)
        print('  t %5.1f | turned about x %+.2f y %+.2f z %+.2f deg (total %.2f) | origin moved %+.1f %+.1f %+.1f mm | end 0.23 m ahead of the origin moves sideways %+.1f, down %+.1f mm | rate since last %.2f deg/s' % (t, *np.degrees(rv), np.degrees(np.linalg.norm(rv)), *(1e3 * sh), 1e3 * (sh + np.cross(rv, [.229, 0, 0]))[1], -1e3 * (sh + np.cross(rv, [.229, 0, 0]))[2], 0 if last is None else (np.degrees(np.linalg.norm(rv)) - last[1]) / (t - last[0]))); last = (t, np.degrees(np.linalg.norm(rv)))
