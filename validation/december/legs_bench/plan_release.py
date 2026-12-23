"""Lowering, opening and withdrawal after the end pose of case 5c (lead). Rules unchanged: hand/arm-rack >= 5 mm, part-rack (not the shelf) >= 3, arm-body >= 5,
joint margin >= 0.05 rad, hand-part >= 1 mm once open. The hand rises while it opens (the index finger opens downwards), then straight -x in the rack frame.
Placement of the part = its TRUE pose at the end of 5c, lowered to contact. Writes nothing if a rule breaks. usage: plan_release.py OUT_LOWER.npz OUT_WITHDRAW.npz
Environment: TRIM_ROOT (workcell folder), ROUTE_CODE, PLANNER_CODE (code folders), STOP8_NPZ (insertion path to the stop), CASE5C_NPZ (recorded end of case 5c), OPEN_JSON (open posture by joint name). Output files are not committed."""
import os, sys, json, numpy as np, mujoco as mj
sys.path.insert(0, os.environ['ROUTE_CODE']); sys.path.insert(0, os.environ['PLANNER_CODE'])   # route modules (feas2, retarget, pose_conv) and the planner package, not in this folder
import feas2 as F2, retarget as R
from pose_conv import R_from_wxyz, b6_planner
from scipy.interpolate import CubicSpline
OVER, LIFT, T_LOW, T_OPEN, T_HOLD, T_WD = 1.7e-3, 4.0e-3, 2.0, 0.5, 0.3, 6.0; X_FRONT = -0.108
cell = R.cell; P = np.load(os.environ['STOP8_NPZ']); names = [str(n) for n in P['joint_names']]
post = {str(k): float(v) for k, v in zip(P['posture_names'], P['posture_values'])}; post.update({str(n): float(v) for n, v in zip(P['leg_names'], P['leg_rows'][-1])}); cell.set_posture(post)
cell.B0[7], cell.B1[7] = -0.9, 0.9; b6 = b6_planner(P['base_ref_pos'][-1], R_from_wxyz(P['base_ref_quat'][-1])); q_end = np.asarray(P['q'][-1], float); T0 = R.wrist_pose(b6, q_end).copy()
# ---- evaluation model with the true state at the end of 5c
m = mj.MjModel.from_xml_path(os.environ['TRIM_ROOT'] + '/g1_free.xml'); d = mj.MjData(m); z = np.load(os.environ['CASE5C_NPZ'], allow_pickle=True); qs = z['qpos'][-1].copy()
adr = [m.joint(n).qposadr[0] for n in names]; err = qs[adr] - q_end; print('arm at the end minus command (mrad)', np.round(1e3 * err, 1))
OPEN = json.load(open(os.environ['OPEN_JSON'])); part = m.body('part_S15').id; pa = m.jnt_qposadr[m.body_jntadr[part]]
G = lambda f: [g for g in range(m.ngeom) if m.geom_contype[g] and f(m.body(m.geom_bodyid[g]).name, m.geom(g).name)]
hand = G(lambda b, g: b.startswith(('right_hand', 'right_wrist', 'right_elbow'))); pg = G(lambda b, g: b == 'part_S15'); shelf = G(lambda b, g: g == 'target_row1_shelf'); rack = G(lambda b, g: g.startswith('target_') and g != 'target_row1_shelf'); fr = np.zeros(6)
def dm(A, B, c=.06):
    v = c
    for a in A:
        for h in B:
            if m.geom_type[h] != 0 and np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[h]) - m.geom_rbound[a] - m.geom_rbound[h] > v: continue
            v = min(v, mj.mj_geomDistance(m, d, a, h, v, fr))
    return 1e3 * v
d.qpos[:] = qs; mj.mj_kinematics(m, d); H = dm(pg, shelf) * 1e-3; print('part above the shelf %.2f mm, part to rack %.2f mm' % (1e3 * H, dm(pg, rack)))
DOWN = H + OVER
def front(q8, fing):
    x = -9
    qq = qs.copy(); qq[adr] = q8 + err
    for n, v in fing.items(): qq[m.joint(n).qposadr[0]] = v
    d.qpos[:] = qq; mj.mj_kinematics(m, d)
    for g in hand:
        if m.body(m.geom_bodyid[g]).name.startswith('right_hand'):
            if m.geom_type[g] == 7: k = m.geom_dataid[g]; V = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]; x = max(x, V[:, 0].max())
            else: x = max(x, d.geom_xpos[g][0] + m.geom_rbound[g])
    return x
def solve(offs, seed):
    out = []; q = seed.copy()
    for o in offs:
        T = T0.copy(); T[:3, 3] += o; q2, pe, re = cell._ik_ok(T, q, b6)
        if pe > .1 or re > 2e-3: raise SystemExit('IK %.2f mm %.4f rad at %s' % (pe, re, o))
        if abs(q2 - q).max() > .08: raise SystemExit('step %.3f at %s' % (abs(q2 - q).max(), o))
        q = q2; out.append(q.copy())
    return np.array(out)
def spl(u, Q): return CubicSpline(u, Q, axis=0)
sm = lambda u: 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5                  # zero speed and acceleration at both ends
u1 = np.linspace(0, 1, 15); Q1 = solve([[0, 0, -DOWN * u] for u in u1[1:]], q_end); S1 = spl(u1, np.vstack([q_end, Q1]))
Q2 = solve([[0, 0, -DOWN + (OVER + LIFT) * u] for u in u1[1:]], Q1[-1]); S2 = spl(u1, np.vstack([Q1[-1], Q2])); fx = front(Q2[-1], OPEN); L = fx - X_FRONT; print('hand front %.1f mm inside, withdrawal %.1f mm' % (1e3 * fx, 1e3 * L))
u3 = np.linspace(0, 1, 111); Q3 = solve([[-L * u, 0, -H + LIFT] for u in u3[1:]], Q2[-1]); S3 = spl(u3, np.vstack([Q2[-1], Q3]))
t1 = np.arange(0, T_LOW + 1e-9, .01); q1 = S1(sm(t1 / T_LOW)); t2 = np.arange(0, T_OPEN + T_HOLD + T_WD + 1e-9, .01)
q2 = np.array([S2(sm(min(t / T_OPEN, 1))) if t < T_OPEN + T_HOLD else S3(sm((t - T_OPEN - T_HOLD) / T_WD)) for t in t2]); q1[0] = q_end
bad = []; low = {}
def note(k, v, lim, where):
    low[k] = min(low.get(k, (9e9, '')), (round(float(v), 2), where));
    if v < lim: bad.append((k, round(float(v), 2), where))
closed = {n: float(qs[m.joint(n).qposadr[0]]) for n in OPEN}; REST = qs.copy(); REST[pa + 2] -= H
W5 = np.linalg.inv(R.wrist_pose(b6, q_end))
for lab, tt, qq_ in (('lower', t1, q1), ('withdraw', t2, q2)):
    v = np.gradient(qq_, .01, axis=0); a = np.gradient(v, .01, axis=0); print(lab, 'rows', len(tt), 'max speed %.3f acc %.3f step %.4f' % (abs(v).max(), abs(a).max(), abs(np.diff(qq_, axis=0)).max()))
    for i in list(range(0, len(tt), 5)) + [len(tt) - 1]:
        t = tt[i]; uo = 0. if lab == 'lower' else min(t / T_OPEN, 1.); uo = uo * uo * (3 - 2 * uo); s = REST.copy(); s[adr] = qq_[i] + err
        for n, vv in OPEN.items(): s[m.joint(n).qposadr[0]] = (1 - uo) * closed[n] + uo * vv
        if lab == 'lower': s[pa:pa + 3] = qs[pa:pa + 3] + [0, 0, -min(H, DOWN * float(sm(t / T_LOW)))]
        d.qpos[:] = s; mj.mj_kinematics(m, d); w_ = '%s %.2f' % (lab, t)
        note('hand-shelf', dm(hand, shelf), 5, w_); note('hand-rack', dm(hand, rack), 5, w_)
        if lab == 'lower': note('part-wall', dm(pg, rack), 3, w_)
        elif t >= T_OPEN: note('hand-part', dm(hand, pg), 1, w_)
        F_ = np.array([s[m.joint(n).qposadr[0]] for n in OPEN]); c = cell.clearances(b6, qq_[i][:7], qq_[i][7], P['W'], F_); note('arm-body', 1e3 * float(c['arm_body'][0]), 5, w_); note('body-rack', 1e3 * float(c['body_rack'][0]), 30, w_)
        note('joint margin mrad', 1e3 * float(np.minimum(qq_[i][:7] - R.LO, R.HI - qq_[i][:7]).min()), 50, w_)
print('smallest values:', low); print('rules broken:', bad[:12] or 'none')
if bad: raise SystemExit('NOT WRITTEN')
for f, t, q in ((sys.argv[1], t1, q1), (sys.argv[2], t2, q2)): np.savez(f, t=t, q=q, joint_names=np.array(names), plan_end_s=t[-1], open_s=T_OPEN, hold_s=T_HOLD, overlap_m=OVER, lift_m=LIFT, source=os.path.basename(os.environ['STOP8_NPZ']))
print('written')
