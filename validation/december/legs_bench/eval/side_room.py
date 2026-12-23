# NOT REVIEWED YET. Evaluation with simulator truth, never part of the robot's control. Local paths are arguments or
# environment variables (see --help). Prints numbers only; writes no files.
"""Free space left (part to wall D01) and right (hand/wrist to target_cheek0_1) along the last part of a path, predicted from the recording. usage as check_two_pose.py"""
import sys, io, contextlib, numpy as np, mujoco as mj
import os
def need(k):
    v = os.environ.get(k)
    if v is None or v == '':
        sys.exit('missing environment variable %s: see the usage (--help)' % k)
    return v
USAGE = """Usage: python -B side_room.py N.npz O.npz Z.npz T0
Runs check_two_pose.py with the same arguments and the side clearance step (in the same folder).
Environment: TRIM_ROOT."""
if len(sys.argv) < 5 or sys.argv[1] in ('-h', '--help'):
    print(USAGE)
    print('ended: no evaluation (give the arguments shown above)' if len(sys.argv) < 5 else 'ended: help shown')
    sys.exit(0 if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help') else 2)
sys.argv = sys.argv[:5] + ['100000']
with contextlib.redirect_stdout(io.StringIO()): exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'check_two_pose.py')).read())
D01 = m.geom('target_divider_D01').id; CH = m.geom('target_cheek0_1').id; hand = [g for g in arm if 'wrist' in bn(g) or 'hand' in bn(g) or 'elbow' in bn(g)]
for k in list(range(len(qn) - 600, len(qn), 40)) + [len(qn) - 1]:
    j = len(qo) - 1 if k == len(qn) - 1 else min(k0 + int(np.searchsorted(mono, min(xn[k], mono[-1]))), len(qo) - 1); i = ri(T0 + to[j]); W = inhand(i); state(i, rq[i][adr] + (qn[k] - qo[j]), W); s = shape()
    a = min(1e3 * mj.mj_geomDistance(m, d, g, D01, .1, fr) for g in pg); b = min((1e3 * mj.mj_geomDistance(m, d, g, CH, .1, fr), bn(g)) for g in hand); c = min(1e3 * mj.mj_geomDistance(m, d, g, CH, .1, fr) for g in pg)
    V = np.vstack([verts(g) for g in pg if m.geom_type[g] == 7]); u, sv, vt = np.linalg.svd(V - V.mean(0), full_matrices=False); ax = vt[0] * np.sign(vt[0][0])
    print('t %.2f nose x %.3f | wall-part %5.1f | hand-cheek %5.1f (%s) part-cheek %5.1f | sum %5.1f | best extra dy %+.1f | part yaw %.2f pitch %.2f' % (tn[k], s[0], a, b[0], b[1], c, a + min(b[0], c), ((min(b[0], c + 2) - 5) - (a - 3)) / 2, np.degrees(np.arctan2(ax[1], ax[0])), s[1]))
