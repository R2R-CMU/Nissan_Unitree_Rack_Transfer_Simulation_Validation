# NOT REVIEWED YET. Evaluation with simulator truth, never part of the robot's control. Local paths are arguments or
# environment variables (see --help). Prints numbers only; writes no files.
"""Prediction for a changed insertion path from the recording of the old one (planning/evaluation, truth used offline only).
usage: check_two_pose.py NEW.npz OLD.npz REC_OF_OLD.npz T0 [STEP]
For each row of NEW after the split: row of OLD with the same planned wrist x; joints = recorded joints at that moment + (q_new - q_old); body, legs,
fingers and the part in the hand from the recording at that moment ('as recorded'), and with fixed in-hand poses of the times in FIX."""
import sys, numpy as np, mujoco as mj
import os
def need(k):
    v = os.environ.get(k)
    if v is None or v == '':
        sys.exit('missing environment variable %s: see the usage (--help)' % k)
    return v
USAGE = """Usage: python -B check_two_pose.py N.npz O.npz Z.npz T0
Environment: TRIM_ROOT (folder with g1_free.xml)."""
if len(sys.argv) < 5 or sys.argv[1] in ('-h', '--help'):
    print(USAGE)
    print('ended: no evaluation (give the arguments shown above)' if len(sys.argv) < 5 else 'ended: help shown')
    sys.exit(0 if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help') else 2)
N = np.load(sys.argv[1], allow_pickle=True); O = np.load(sys.argv[2], allow_pickle=True); Z = np.load(sys.argv[3], allow_pickle=True); T0 = float(sys.argv[4]); st = int(sys.argv[5]) if len(sys.argv) > 5 else 20
FIX = [9.61 + 0.0, 22.5, 24.5]
m = mj.MjModel.from_xml_path(need('TRIM_ROOT') + '/g1_free.xml'); d = mj.MjData(m); fr = np.zeros(6)
rt = np.array(Z['t']); rq = np.array(Z['qpos'], float); tn, qn = np.array(N['t'], float), np.array(N['q'], float); to, qo = np.array(O['t'], float), np.array(O['q'], float)
nm = [str(x) for x in N['joint_names']]; assert nm == [str(x) for x in O['joint_names']]; adr = [m.joint(x).qposadr[0] for x in nm]
part = m.body('part_S15').id; pa = m.jnt_qposadr[m.body_jntadr[part]]; w = m.body('right_wrist_yaw_link').id
ri = lambda t: int(np.argmin(abs(rt - t)))
def inhand(i):
    d.qpos[:] = rq[i]; mj.mj_kinematics(m, d); R = d.xmat[w].reshape(3, 3).copy(); return R.T @ (d.xpos[part] - d.xpos[w]), R.T @ d.xmat[part].reshape(3, 3)
def wx(q, s): d.qpos[:] = s; d.qpos[adr] = q; mj.mj_kinematics(m, d); return d.xpos[w][0]
pg = [g for g in range(m.ngeom) if m.geom_bodyid[g] == part and m.geom_contype[g]]; rack = [g for g in range(m.ngeom) if m.geom_contype[g] and (m.geom(g).name or '').startswith('target_')]
root = m.body('pelvis').id; rob = [g for g in range(m.ngeom) if m.body_rootid[m.geom_bodyid[g]] == root and m.geom_contype[g]]; bn = lambda g: m.body(m.geom_bodyid[g]).name
arm = [g for g in rob if any(k in bn(g) for k in ('right_shoulder', 'right_elbow', 'right_wrist', 'right_hand'))]; low = [g for g in arm if any(k in bn(g) for k in ('elbow', 'wrist', 'hand'))]
trunk = [g for g in rob if any(k in bn(g) for k in ('torso', 'pelvis', 'waist', 'head', 'left_', 'right_hip', 'right_knee', 'right_ankle'))]
def verts(g): k = m.geom_dataid[g]; return m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
def dmin(A, B, lim=.12):
    best = (1e3 * lim, '', '')
    for a in A:
        for b in B:
            if np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - m.geom_rbound[a] - (m.geom_rbound[b] if m.geom_rbound[b] > 0 else 9) > best[0] / 1e3: continue
            v = 1e3 * mj.mj_geomDistance(m, d, a, b, lim, fr)
            if v < best[0]: best = (v, bn(a), m.geom(b).name or bn(b))
    return best
def state(i, q, W):
    d.qpos[:] = rq[i]; d.qpos[adr] = q; mj.mj_kinematics(m, d); R = d.xmat[w].reshape(3, 3); d.qpos[pa:pa + 3] = d.xpos[w] + R @ W[0]; e = np.zeros(4); mj.mju_mat2Quat(e, (R @ W[1]).ravel()); d.qpos[pa + 3:pa + 7] = e; mj.mj_kinematics(m, d)
def shape():
    V = np.vstack([verts(g) for g in pg if m.geom_type[g] == 7]); u, s, vt = np.linalg.svd(V - V.mean(0), full_matrices=False); ax = vt[0] * np.sign(vt[0][0]); x = V[:, 0]
    return x.max(), np.degrees(np.arcsin(ax[2])), 1e3 * (V[x < np.quantile(x, .1), 2].min() - 1.03), 1e3 * (V[x > np.quantile(x, .9), 2].min() - 1.03), 1e3 * (V[:, 2].min() - 1.03)
s0 = rq[ri(T0)]; k0 = int(np.argmax(np.abs(qn[:len(qo)][:min(len(qn), len(qo))] - qo[:min(len(qn), len(qo))]).max(1) > 1e-9)); print('paths equal up to %.2f s' % tn[max(k0 - 1, 0)])
xo = np.array([wx(q, s0) for q in qo]); xn = np.array([wx(q, s0) for q in qn]); ko = np.arange(len(qo)); late = ko >= k0; mono = np.maximum.accumulate(xo[late])
print('control: the recording itself (old path), end:'); 
for tag, q, i in [('old, as recorded', None, ri(T0 + to[-1]))]:
    state(i, rq[i][adr], inhand(i)); x = shape(); p = dmin(pg, rack); print('  %-22s pitch %.2f rear %.1f nose %.1f lowest %.1f mm above shelf | part-rack %.2f %s' % (tag, *x[1:], p[0], p[2]))
Ws = {'as recorded': None}; Ws.update({'in-hand of %.2f s' % T: inhand(ri(T)) for T in FIX}); rows = sorted(set(list(range(k0, len(qn), st)) + [len(qn) - 1])); end = {}; worst = {}
for k in rows:
    j = k0 + int(np.searchsorted(mono, min(xn[k], mono[-1]))); j = min(j, len(qo) - 1)
    if k == len(qn) - 1: j = len(qo) - 1
    i = ri(T0 + to[j]); q = rq[i][adr] + (qn[k] - qo[j])
    for tag, W in Ws.items():
        state(i, q, W if W is not None else inhand(i)) if W is not None else (lambda WW: state(i, q, WW))(inhand(i))
        a = {'part-rack': dmin(pg, rack), 'arm-rack': dmin(low, rack), 'arm-body': dmin(low, trunk), 'part-body': dmin(pg, trunk)}
        for kk, v in a.items():
            if v[0] < worst.get((tag, kk), (1e9,))[0]: worst[(tag, kk)] = (v[0], tn[k], v[1], v[2])
        if k == len(qn) - 1:
            top = min([1e3 * mj.mj_geomDistance(m, d, g, r, .3, fr) for g in pg for r in rack if d.geom_xpos[r][2] > 1.2] + [300]); div = min(1e3 * mj.mj_geomDistance(m, d, g, m.geom('target_divider_D01').id, .3, fr) for g in pg); end[tag] = (*shape(), div, top)
rng = np.array([m.joint(x).range for x in nm]); mg = np.minimum(qn - rng[:, 0], rng[:, 1] - qn); print('joint margin %.3f rad (%s)' % (mg.min(), nm[np.unravel_index(mg.argmin(), mg.shape)[1]]))
R = d.xmat
for tag, e in end.items(): print('END %-20s nose x %.3f pitch %.2f deg | above shelf: rear %.1f nose %.1f lowest %.1f mm, difference %.1f | wall D01 %.1f | things above z 1.2: %.0f mm' % (tag, *e[:5], abs(e[2] - e[3]), *e[5:]))
LIM = {'part-rack': 3, 'arm-rack': 5, 'arm-body': 5, 'part-body': 10}
for (tag, kk), v in worst.items(): print('%-6s %-20s %-10s min %.2f mm at %.2f s (%s / %s) limit %d' % ('ok' if v[0] >= LIM[kk] else 'BREAKS', tag, kk, *v, LIM[kk]))
