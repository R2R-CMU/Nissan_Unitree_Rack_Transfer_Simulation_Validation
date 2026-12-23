"""First-step torque check of a bench14 hold run (test, not part of the bench).

Reference (coordinator's rule): the H6b run applied torque = gravity term + kp*(cmd - q) - kd*qdot with cmd constant.
  cmd = q at the walk start row (state row 0) + offset of the walk, where the offset = (bus torque at the walk start T0 - gravity term - part
        weight term) / kp, with the recorded bus of the walk (BENCH_RUN at BENCH_T0), as bench14 does.
  Expected first step of the hold = gravity term at the last H6b row + part weight term there + kp*(cmd - q_last) - kd*qdot_last.
Check: max |bench first-step torque - expected| over every arm, waist and finger joint <= 0.02 Nm.
Explained (not an error): bench first-step torque minus the bus torque at T0 is the change from walk start row to the last H6b row
  (gravity term change, kp*dq, kd*qdot); it is reported, not limited.

Usage: check_first_step.py STATE.npz RUN_FOLDER T0 STAGE1.npz      (env TRIM_ROOT)
"""
import sys, os, numpy as np, mujoco as mj
ROOT = os.environ['TRIM_ROOT']; STATE, RUN, T0, STAGE = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4]
m = mj.MjModel.from_xml_path(ROOT + '/g1_free.xml'); d = mj.MjData(m)
Z = np.load(STAGE, allow_pickle=True); ACT = [str(n) for n in Z['ACT_names']]; tau0 = np.asarray(Z['tau_step0'], float)
S = np.load(STATE, allow_pickle=True); tt = np.asarray(S['t'], float); qq = np.asarray(S['qpos'], float)
G = 9.81; wrist = m.body('right_wrist_yaw_link').id; part = m.body('part_S15').id; mp = float(m.body_mass[part])
hv = np.array([m.joint(n).dofadr[0] for n in ACT]); hq = np.array([m.joint(n).qposadr[0] for n in ACT]); hand = np.array(['hand' in n for n in ACT])
def gain(n):
    if 'hand' in n: return 5.0, 0.5
    if 'waist' in n: return 600.0, 25.0
    if 'shoulder' in n or 'elbow' in n: return 255.0, 9.0
    return 120.0, 2.5
kp, kd = np.array([gain(n) for n in ACT]).T
def bias_and_part(q):
    d.qpos[:] = q; d.qvel[:] = 0; mj.mj_forward(m, d)
    jp = np.zeros((3, m.nv)); mj.mj_jac(m, d, jp, None, d.xipos[part], wrist); pc = (jp.T @ np.array([0, 0, mp * G]))[hv]
    return d.qfrc_bias[hv].copy(), np.where(hand, 0.0, pc)
# bus torque at T0 (same mapping as bench14)
bus = np.load(RUN + '/bus.npz', allow_pickle=True); tr = np.asarray(bus['ctrl'][int(round(T0 / float(bus['dt'])))], float)
aj = [m.joint(m.actuator_trnid[i][0]).name for i in range(m.nu)]; tau_rec = np.array([tr[aj.index(n)] for n in ACT])
b0, p0 = bias_and_part(qq[0]); off = (tau_rec - b0 - p0) / kp; cmd = qq[0][hq] + off
bL, pL = bias_and_part(qq[-1]); v = np.zeros(m.nv); mj.mj_differentiatePos(m, v, float(tt[-1] - tt[-2]), qq[-2], qq[-1]); vL = v[hv]
expected = bL + pL + kp * (cmd - qq[-1][hq]) - kd * vL
res = tau0 - expected; k = int(np.argmax(abs(res)))
print('first-step check: max |bench - formula| %.4f Nm at %s (limit 0.02 Nm): %s' % (abs(res).max(), ACT[k], 'PASS' if abs(res).max() <= 0.02 else 'NOT PASSED'))
ex = tau_rec - tau0; j = int(np.argmax(abs(ex)))
print('explained change (not limited): bus torque at T0 minus first-step torque, max %.3f Nm at %s' % (abs(ex).max(), ACT[j]))
