# NOT REVIEWED YET. Evaluation with simulator truth, never part of the robot's control. Local paths are arguments or
# environment variables (see --help). Prints numbers only; writes no files.
"""Leg displacement recorded by the controller (transit_legs.json, lat_hold) against the true pelvis displacement over the same time, in the frame of the start heading. usage: odo_vs_truth.py RUNDIR ..."""
import sys, os, json, numpy as np
from scipy.spatial.transform import Rotation as R
import os
def need(k):
    v = os.environ.get(k)
    if v is None or v == '':
        sys.exit('missing environment variable %s: see the usage (--help)' % k)
    return v
USAGE = """Usage: python -B odo_vs_truth.py RUNDIR [RUNDIR2 ...]
Leg displacement recorded by the controller against the true pelvis displacement (RUNDIR must hold transit_legs.json and trajectory.npz)."""
if len(sys.argv) < 2 or sys.argv[1] in ('-h', '--help'):
    print(USAGE)
    print('ended: no evaluation (give the arguments shown above)' if len(sys.argv) < 2 else 'ended: help shown')
    sys.exit(0 if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help') else 2)
for run in sys.argv[1:]:
    L = json.load(open(run + '/transit_legs.json')); L = L if isinstance(L, list) else L['legs']; x = [l for l in L if l.get('kind') == 'lat_hold'][0]
    z = np.load(run + '/trajectory.npz', allow_pickle=True); t = np.array(z['time'], float); q = np.array(z['qpos'], float); te = x['t_end']; ts = te - x['duration_s']
    a, b = [int(np.argmin(abs(t - v))) for v in (ts, te)]; ya, yb = [R.from_quat(q[i][[4, 5, 6, 3]]).as_euler('ZYX')[0] for i in (a, b)]; dw = q[b, :2] - q[a, :2]
    c, s = np.cos(ya), np.sin(ya); body = np.array([c * dw[0] + s * dw[1], -s * dw[0] + c * dw[1]])
    c, s = np.cos(yb), np.sin(yb); end = np.array([c * dw[0] + s * dw[1], -s * dw[0] + c * dw[1]])
    f, l, y = x.get('forward_m'), x.get('lateral_m'), x.get('yaw_rad')
    print('%s %.2f-%.2f s | recorded fwd %+.4f lat %+.4f yaw %+.2f deg | truth (start heading) fwd %+.4f lat %+.4f yaw %+.2f | truth (world) x %+.4f y %+.4f | error start-heading %+.1f %+.1f mm, END-heading %+.1f %+.1f mm, yaw %+.2f deg' % (os.path.basename(run), ts, te, f, l, np.degrees(y), *body, np.degrees(yb - ya), *dw, *(1e3 * (np.array([f, l]) - body)), *(1e3 * (np.array([f, l]) - end)), np.degrees(y - (yb - ya))))
