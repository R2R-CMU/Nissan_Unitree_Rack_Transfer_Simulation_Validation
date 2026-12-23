"""S0-16a3 H6b test (commit 2). Pass conditions, written before any run on commit 2:
 - residual of the six free-body equations, computed here from LQ.Design (not from linear_status), below 0.01 N and 0.01 N m at
   roll and pitch 0, 1, 2, 3 deg and at the six real take-over states (v13 walks);
 - at the H pose u0 equals the H table's u0 to 1e-6 Nm;
 - planted errors really planted and found by the independent residual: correction left out (H split kept), sign turned
   (2 W_H - W_new); the part mass left out is checked with the part weight removed from the right-hand side;
 - flag off: build_hold_law(split_prep=False) does not call build_split_linear and gives the same table;
 - refusal values (edge, friction, tilt) are reported for the six states.
Data: the six v13 walks, given by TRIM_V13_WALKS (lines: run folder and gate time)."""
import os, sys, time
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
from trimstack import armhold_law as AH, standlqr as LQ, insert_cont as IC
ROOT = os.environ['TRIM_ROOT']                                   # the workcell folder (model g1_free.xml)
WALK_FILE = os.environ['TRIM_V13_WALKS']                           # lines: 'run_folder gate_time' (six walks)
TOL_N, TOL_NM, TOL_U = 0.01, 0.01, 1e-6
m = mj.MjModel.from_xml_path(ROOT + '/g1_free.xml'); m.opt.impratio = 50; d = mj.MjData(m)
wrist = m.body('right_wrist_yaw_link').id; part = m.body('part_S15').id; mp = float(m.body_mass[part])
names = list(IC.PATH_JOINTS)
WALKS = []
for line in open(WALK_FILE):
    f, g = line.split(); WALKS.append((f, float(g)))
def truth(run, t_req):
    z = np.load(run + '/trajectory.npz', allow_pickle=True); zt = np.asarray(z['time'], float); ZQ = np.asarray(z['qpos'], float)
    k = min(max(int(np.searchsorted(zt, t_req)), 1), len(zt) - 1); w = (t_req - zt[k - 1]) / (zt[k] - zt[k - 1])
    q = (1 - w) * ZQ[k - 1] + w * ZQ[k]; q[3:7] /= np.linalg.norm(q[3:7]); return q
def W_of(q):
    d.qpos[:] = q; mj.mj_forward(m, d); Rw = d.xmat[wrist].reshape(3, 3); Rp = d.xmat[part].reshape(3, 3)
    W = np.eye(4); W[:3, :3] = Rw.T @ Rp; W[:3, 3] = Rw.T @ (d.xpos[part] - d.xpos[wrist]); com_cad = Rp.T @ (d.xipos[part] - d.xpos[part])
    return W, com_cad
def pose(q, roll_deg, pitch_deg):
    qq = q.copy(); R = Rot.from_quat([q[4], q[5], q[6], q[3]]) * Rot.from_euler('xy', [roll_deg, pitch_deg], degrees=True)
    e = R.as_quat(); qq[3:7] = [e[3], e[0], e[1], e[2]]; return qq
def build(qH, W, com_cad, split_prep=True):
    J = qH[7:50].copy(); path = np.tile(J[[m.joint(n).qposadr[0] - 7 for n in names]], (2, 1))
    return AH.build_hold_law(m, path, names, J, qH[3:7].copy(), qH[0:3], wrist, mp, W, com_cad, split_prep=split_prep)
def resid(qs, W_cand, with_part=True):
    """Independent six-equation residual (N, N m) from LQ.Design: sum of the foot wrenches against gravity of robot and part."""
    D = LQ.Design(m, qs); W, com_cad = W_of(qs); com_w = W[:3, :3] @ com_cad + W[:3, 3]
    part_g = LQ.part_generalized(m, qs, D.dofs, wrist, mp, part_com=com_w) if with_part else 0.0
    b18 = D.b0[D.dofs] - part_g; G = D.J.T[:6, :]; r = b18[:6] - G @ np.asarray(W_cand, float)
    return float(np.abs(r[:3]).max()), float(np.abs(r[3:]).max())
def max_resid(qs, Wc, with_part=True):
    a, b = resid(qs, Wc, with_part); return max(a, b)
fails = []; ts_all = []; prep = []; first_calls = []; report = []
for run, tg in WALKS:
    tag = run.split('/')[-2]
    qH = truth(run, tg); WH, cH = W_of(qH)
    law = build(qH, WH, cH); prep.append(law.linear['prep_wall_s'])
    u_table = law.u0[0].copy(); W_H = law.linear['W'].copy()
    u_at_H = law.retake(qH[7:50], qH[3:7], qH[0:3], WH)
    if np.abs(u_at_H - u_table).max() > TOL_U: fails.append('%s: H pose u0 differs %.2e' % (tag, np.abs(u_at_H - u_table).max()))
    qS = truth(run, tg + 0.5); WS, _ = W_of(qS)
    cases = [('takeover', qS)] + [('roll%d' % a, pose(qH, a, 0)) for a in (1, 2, 3)] + [('pitch%d' % a, pose(qH, 0, a)) for a in (1, 2, 3)]
    for name, qq in cases:
        WQ, _ = W_of(qq); lw = build(qH, WH, cH)
        t1 = time.perf_counter(); u = lw.retake(qq[7:50], qq[3:7], qq[0:3], WQ); first_calls.append(time.perf_counter() - t1)
        st = lw.linear_status
        if lw.W_last[1] is None: fails.append('%s %s: no candidate' % (tag, name)); continue
        Wc = np.array(lw.W_last[1], float)
        rn, rm = resid(qq, Wc)
        if rn > TOL_N or rm > TOL_NM: fails.append('%s %s residual %.3e N %.3e Nm' % (tag, name, rn, rm))   # asserted also for refused cases
        report.append('%s %s: edge %s mm, friction %s (limit %.2f), tilt %s deg, Mz %s Nm, residual %.1e N %.1e Nm%s' % (
            tag, name, ['%.1f' % e for e in st['edge_mm']], ['%.3f' % f for f in st['friction']], st['friction_limit'],
            ['%.2f' % x for x in st['tilt_deg']], ['%.3f' % x for x in st['mz_Nm']], rn, rm, '' if st['refused'] is None else ' REFUSED: ' + st['refused']))
    ts = []
    for _ in range(100):
        t1 = time.perf_counter(); lw.retake(qS[7:50], qS[3:7], qS[0:3], WS); ts.append(time.perf_counter() - t1)
    ts_all += ts
# planted errors on the last walk, pitch 3 deg (inputs snapshotted before any other call)
qp3 = pose(qH, 0, 3); Wq, _ = W_of(qp3); lp = build(qH, WH, cH); lp.retake(qp3[7:50], qp3[3:7], qp3[0:3], Wq)
W_H_snap = np.array(lp.linear['W'], float); W_new_snap = np.array(lp.W_last[1], float)
pa = max_resid(qp3, W_H_snap)                                              # correction left out
pb = max_resid(qp3, 2 * W_H_snap - W_new_snap)                              # sign turned
W_nopart = W_H_snap.copy(); D3 = LQ.Design(m, qp3); W3, cc3 = W_of(qp3); com3 = W3[:3, :3] @ cc3 + W3[:3, 3]
Gm = D3.J.T[:6, :]; S = np.array([1, 1, 1, .05**2, .05**2, .05**2] * 2); be_np = D3.b0[D3.dofs][:6]
W_nopart = W_H_snap + S * (Gm.T @ np.linalg.solve((Gm * S) @ Gm.T, be_np - Gm @ W_H_snap))
pc = max_resid(qp3, W_nopart)                                              # part mass left out of the correction
for nm, v in [('correction left out', pa), ('sign turned', pb), ('part mass left out', pc)]:
    if not v > TOL_N: fails.append('planted %s not found: %.4f' % (nm, v))
print('planted errors (largest residual, N or N m, last walk, pitch 3 deg): left out %.2f, sign turned %.2f, part left out %.2f' % (pa, pb, pc))
# flag off: no split solve, same table
qf = truth(*WALKS[0]); Wf, cf = W_of(qf); off = build(qf, Wf, cf, split_prep=False); on = build(qf, Wf, cf, split_prep=True)
if off.linear is not None: fails.append('flag off: split built')
for k in ('u0', 'legs', 'arm_rows'):
    if not np.array_equal(getattr(off, k) if hasattr(off, k) else off.u0, getattr(on, k) if hasattr(on, k) else on.u0): fails.append('flag off: table %s differs' % k)
for line in report: print(line)
ts = np.array(ts_all); fc = np.array(first_calls)
print('call time over %d calls: median %.2f ms, 99 %% %.2f ms, largest %.2f ms; first call after the warm-up (six states): median %.2f ms, largest %.2f ms; H preparation %.2f s wall (max)' % (
    len(ts), 1e3 * np.median(ts), 1e3 * np.percentile(ts, 99), 1e3 * ts.max(), 1e3 * np.median(fc), 1e3 * fc.max(), max(prep)))
assert not fails, fails
print('PASS test_armhold_retake')
