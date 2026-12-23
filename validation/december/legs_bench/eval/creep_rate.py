# NOT REVIEWED YET. Evaluation with simulator truth, never part of the robot's control. Local paths are arguments or
# environment variables (see --help). Prints numbers only; writes no files.
"""Speed of the part's turning in the hand and motion of its front end (0.229 m ahead of the origin along the part's long axis), seconds bins; truth, evaluation only. usage: creep_rate.py T0 T1 BIN FILE [IMP]"""
import sys, numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as R
import os
def need(k):
    v = os.environ.get(k)
    if v is None or v == '':
        sys.exit('missing environment variable %s: see the usage (--help)' % k)
    return v
USAGE = """Usage: python -B creep_rate.py T0 T1 B FILE.npz
Environment: TRIM_ROOT. T0, T1 (s) window, B (body reference). Prints numbers only."""
if len(sys.argv) < 5 or sys.argv[1] in ('-h', '--help'):
    print(USAGE)
    print('ended: no evaluation (give the arguments shown above)' if len(sys.argv) < 5 else 'ended: help shown')
    sys.exit(0 if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help') else 2)
T0, T1, B = map(float, sys.argv[1:4]); m = mj.MjModel.from_xml_path(need('TRIM_ROOT') + '/g1_free.xml'); d = mj.MjData(m); p = m.body('part_S15').id; w = m.body('right_wrist_yaw_link').id
z = np.load(sys.argv[4], allow_pickle=True); tk = 't' if 't' in z.files else 'time'; t = np.array(z[tk]); qp = z['qpos']
pg = [g for g in range(m.ngeom) if m.geom_bodyid[g] == p and m.geom_contype[g] and m.geom_type[g] == 7]; k = m.geom_dataid[pg[0]]
def st(x): i = int(np.argmin(abs(t - x))); d.qpos[:] = qp[i]; mj.mj_kinematics(m, d); Rw = d.xmat[w].reshape(3, 3).copy(); Rp = d.xmat[p].reshape(3, 3).copy(); return Rw, Rw.T @ (d.xpos[p] - d.xpos[w]), Rw.T @ Rp
V = np.vstack([m.mesh_vert[m.mesh_vertadr[m.geom_dataid[g]]:m.mesh_vertadr[m.geom_dataid[g]] + m.mesh_vertnum[m.geom_dataid[g]]] @ R.from_quat(m.geom_quat[g][[1, 2, 3, 0]]).as_matrix().T + m.geom_pos[g] for g in pg]); u, s, vt = np.linalg.svd(V - V.mean(0), full_matrices=False); e = V[np.argmax(abs((V - V.mean(0)) @ vt[0]))]
Rw, a0, r0 = st(T0); e2 = V[np.argmin((V - V.mean(0)) @ vt[0])]; e1 = V[np.argmax((V - V.mean(0)) @ vt[0])]; tot = []
for x in np.arange(T0, T1 + 1e-6, B):
    Rw, a, r = st(x); D = [Rw @ ((a + r @ q) - (a0 + r0 @ q)) * 1e3 for q in (e1, e2)]; tot.append((x, np.degrees(np.linalg.norm(R.from_matrix(r @ r0.T).as_rotvec())), np.linalg.norm(1e3 * (a - a0)), np.linalg.norm(D[0]), np.linalg.norm(D[1])))
print(sys.argv[4].split('/')[-1], '| t:deg/origin mm/larger end mm:', ' '.join('%.0f:%.2f/%.1f/%.1f' % (x[0], x[1], x[2], max(x[3:])) for x in tot)); print('   mean speed of the larger end: %.2f mm/s over %.1f s' % (max(tot[-1][3:]) / (tot[-1][0] - T0), tot[-1][0] - T0))
