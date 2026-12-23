# NOT REVIEWED YET. Evaluation with simulator truth, never part of the robot's control. Local paths are arguments or
# environment variables (see --help). Prints numbers only; writes no files.
"""Pose of the held part relative to the slot at a given time of a bench run: tilt, height of the lowest/highest underside, distances. Truth, planning of bench paths and evaluation only. usage: end_pose.py FILE.npz@T ..."""
import sys, numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as R
import os
def need(k):
    v = os.environ.get(k)
    if v is None or v == '':
        sys.exit('missing environment variable %s: see the usage (--help)' % k)
    return v
USAGE = """Usage: python -B end_pose.py FILE.npz@T [FILE2.npz@T ...]
Pose of the held part relative to the rack at time T (s) of a recorded run: tilt, underside heights, distances.
Environment: TRIM_ROOT (folder with g1_free.xml). Evaluation with truth only."""
if len(sys.argv) < 2 or sys.argv[1] in ('-h', '--help'):
    print(USAGE)
    print('ended: no evaluation (give the arguments shown above)' if len(sys.argv) < 2 else 'ended: help shown')
    sys.exit(0 if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help') else 2)
m = mj.MjModel.from_xml_path(need('TRIM_ROOT') + '/g1_free.xml'); d = mj.MjData(m); part = m.body('part_S15').id; pg = [g for g in range(m.ngeom) if m.geom_bodyid[g] == part and m.geom_contype[g]]
def verts(g): k = m.geom_dataid[g]; return m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
RG = [g for g in range(m.ngeom) if m.geom_contype[g] and m.geom(g).name.startswith('target_')]
for a in sys.argv[1:]:
    f, T = a.split('@'); z = np.load(f, allow_pickle=True); i = int(np.argmin(abs(z['t'] - float(T)))); d.qpos[:] = z['qpos'][i]; mj.mj_kinematics(m, d); V = np.vstack([verts(g) for g in pg if m.geom_type[g] == 7]); c = V.mean(0); u, s, vt = np.linalg.svd(V - c, full_matrices=False); ax = vt[0] * np.sign(vt[0][0]); 
    x = V[:, 0]; lo = V[x < np.quantile(x, .1), 2].min(); hi = V[x > np.quantile(x, .9), 2].min(); dist = {}
    for g in RG:
        v = min(mj.mj_geomDistance(m, d, h, g, .06, None) for h in pg)
        if v < .055: dist[m.geom(g).name] = round(1e3 * v, 2)
    print(f.split('/')[-1], 't %.2f' % z['t'][i], '| x %.3f..%.3f y %.3f..%.3f z %.4f..%.4f' % (*[w for k in range(3) for w in (V[:, k].min(), V[:, k].max())],), '| long axis: pitch %.2f deg (nose %s), yaw %.2f' % (np.degrees(np.arcsin(ax[2])), 'up' if ax[2] > 0 else 'down', np.degrees(np.arctan2(ax[1], ax[0]))), '| underside rear %.4f nose %.4f' % (lo, hi), '| mm to', dist, '| slip %.1f mm %.2f deg, body %s mm %s deg' % (z['slip_mm'][i], z['slip_deg'][i], np.round(z['pel_err_mm'][i], 1), np.round(z['att_err_deg'][i], 2)))
