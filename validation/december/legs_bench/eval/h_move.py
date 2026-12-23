# NOT REVIEWED YET. Evaluation with simulator truth, never part of the robot's control. Local paths are arguments or
# environment variables (see --help). Prints numbers only; writes no files.
"""How far does the standing robot (SONIC) move in the 0.5 s after the H pose sample? Six v13 walks, from the take-over moment on. Same limits as insert_cont (0.3 deg, 2 mm). Truth rows (40 ms), offline only. usage: h_move.py RUN@T ..."""
import sys, os, numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as R
import os
def need(k):
    v = os.environ.get(k)
    if v is None or v == '':
        sys.exit('missing environment variable %s: see the usage (--help)' % k)
    return v
USAGE = """Usage: python -B h_move.py FILE.npz [FILE2.npz ...]
Movement from the gate to the start state (joints, attitude, ankle midpoint).
Environment: TRIM_ROOT; CODE_DIR (folder with trimstack/, armhold law code)."""
if len(sys.argv) < 2 or sys.argv[1] in ('-h', '--help'):
    print(USAGE)
    print('ended: no evaluation (give the arguments shown above)' if len(sys.argv) < 2 else 'ended: help shown')
    sys.exit(0 if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help') else 2)
sys.path.insert(0, need('CODE_DIR')); from trimstack import standlqr as LQ
m = mj.MjModel.from_xml_path(need('TRIM_ROOT') + '/g1_free.xml'); d = mj.MjData(m); feet = [m.body(n).id for n in LQ.FOOT_BODIES]; names = [m.joint(j).name for j in range(1, m.njnt)]
def mid(q):
    d.qpos[:] = 0; d.qpos[3:7] = q[3:7]; d.qpos[7:50] = q[7:50]; mj.mj_kinematics(m, d); return -(d.xpos[feet[0]] + d.xpos[feet[1]]) / 2 * 1e3
for a in sys.argv[1:]:
    run, tg = a.split('@'); tg = float(tg); z = np.load(run + '/trajectory.npz', allow_pickle=True); t = np.array(z['time'], float); q = np.array(z['qpos'], float)[:, :50]; out = []
    for t0 in np.arange(tg, min(t[-1] - .5, tg + (0.3 if 's21' in run else 4)) + 1e-9, .1):
        w = np.where((t > t0 - .2 - 1e-6) & (t <= t0 + 1e-6))[0]; k = int(np.argmin(abs(t - t0 - .5))); a0 = q[w].mean(0); a0[3:7] = R.from_quat(q[w][:, [4, 5, 6, 3]]).mean().as_quat()[[3, 0, 1, 2]]
        dj = np.degrees(abs(q[k, 7:] - a0[7:])); at = np.degrees((R.from_quat(a0[[4, 5, 6, 3]]).inv() * R.from_quat(q[k][[4, 5, 6, 3]])).magnitude()); mm = np.linalg.norm(mid(q[k]) - mid(a0)); out.append((t0 - tg, dj.max(), names[int(dj.argmax())], at, mm))
    ok = [o for o in out if o[1] < .3 and o[3] < .3 and o[4] < 2]
    print(os.path.basename(run), 'windows', len(out), 'within limits', len(ok), 'first at gate +%.1f s' % ok[0][0] if ok else 'NEVER within limits')
    for x in ((0, .3) if 's21' in run else (0, .5, 1, 1.5, 2)):
        o = min(out, key=lambda v: abs(v[0] - x)); print('   gate+%.1f: joint %.2f deg (%s), attitude %.2f deg, ankle mid %.2f mm' % (o[0], o[1], o[2], o[3], o[4]))
