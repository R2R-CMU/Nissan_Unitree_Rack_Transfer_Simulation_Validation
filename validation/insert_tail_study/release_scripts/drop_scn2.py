"""Drop-release scenario, redone step 2-4 (registered c384c1c3). Working fixture (validated), right arm PD + gravity feedforward,
other non-finger joints held by PD on the snapshot values, pelvis by wrench. Rack moved as static geometry. Scratch, analysis."""
import json, sys, time
sys.argv = ['x']
exec(open('creep_val.py').read().split("if __name__ == '__main__':")[0])
from trimstack import bench_snapshot as SNAP
SPEC = mj.mjtState.mjSTATE_INTEGRATION
POST = np.array([-0.107, -0.468, -0.94, 0.0, 0.242, 0.174, 0.069])
RA = list(range(29, 36))
NONARM = [i for i in range(43) if i not in FI and i not in RA]
SHELF = M.geom('target_row1_shelf').id
SIDE = [g for g in TC.IDX['rack'] if g != SHELF]
PARTG = list(TC.IDX['part'])
HANDG = set(TC.IDX['hand']) | set(TC.IDX['wrist'])
D = mj.MjData(M); SNAP.read(M, D, SNAP_PATH); D.qvel[:] = 0; mj.mj_forward(M, D)
c0 = D.ctrl.copy(); snapq = D.qpos.copy()
qa0 = np.array(qa[0], float); qaE = np.array(qa[-1], float)
def fk_wrist(q43):
    X2 = mj.MjData(M); X2.qpos[:7] = base; X2.qpos[7 + ORD] = q43; mj.mj_kinematics(M, X2)
    T = np.eye(4); T[:3, 3] = X2.xpos[TC.WRIST_YAW]; T[:3, :3] = X2.xmat[TC.WRIST_YAW].reshape(3, 3); return T
T_plan0 = fk_wrist(qa0)
T_planE = fk_wrist(qaE)
def wrist_T(Dx):
    mj.mj_kinematics(M, Dx); T = np.eye(4); T[:3, 3] = Dx.xpos[TC.WRIST_YAW]; T[:3, :3] = Dx.xmat[TC.WRIST_YAW].reshape(3, 3); return T
def part_T(Dx):
    p = Dx.qpos[TC.PART_ADR:TC.PART_ADR + 3]; q = Dx.qpos[TC.PART_ADR + 3:TC.PART_ADR + 7]
    T = np.eye(4); T[:3, 3] = p; T[:3, :3] = Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix(); return T
IKD = mj.MjData(M)
def ik_arm(q_start, T_tgt, iters=8):
    q = np.array(q_start, float)
    for it in range(iters):
        X2 = IKD
        X2.qpos[:] = D.qpos; X2.qpos[QA[RA]] = q[RA]
        mj.mj_kinematics(M, X2); mj.mj_comPos(M, X2)
        Tc = np.eye(4); Tc[:3, 3] = X2.xpos[TC.WRIST_YAW]; Tc[:3, :3] = X2.xmat[TC.WRIST_YAW].reshape(3, 3)
        ep = T_tgt[:3, 3] - Tc[:3, 3]; er = Rot.from_matrix(T_tgt[:3, :3] @ Tc[:3, :3].T).as_rotvec()
        if np.linalg.norm(ep) < 5e-5 and np.linalg.norm(er) < 5e-4: break
        jp = np.zeros((3, M.nv)); jr = np.zeros((3, M.nv)); mj.mj_jacBody(M, X2, jp, jr, TC.WRIST_YAW)
        J = np.vstack([jp, jr])[:, DOF[RA]]
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(6), np.r_[ep, er])
        q[RA] += dq
    return q
def ctrl(Dx, arm_tgt, cmd_f, ff_f):
    Dx.qpos[:7] = base_pin; Dx.qvel[:6] = 0
    q = Dx.qpos[QA]; v = Dx.qvel[DOF]
    raw = np.zeros(43)
    raw[NONARM] = c0[NONARM] + Kp[NONARM] * (snapq[QA][NONARM] - q[NONARM]) - Kd[NONARM] * v[NONARM]
    raw[RA] = Dx.qfrc_bias[DOF[RA]] + Kp[RA] * (arm_tgt[RA] - q[RA]) - Kd[RA] * v[RA]
    raw[FI] = ff_f + Kp[FI] * (cmd_f - q[FI]) + pd_damping(Kd[FI], v[FI], np.zeros(7))
    Dx.ctrl[:] = np.clip(raw, -LIM, LIM)
    e = np.zeros(3); qi = np.zeros(4); mj.mju_negQuat(qi, Dx.qpos[3:7]); dq = np.zeros(4); mj.mju_mulQuat(dq, qi, base_q[3:7]); mj.mju_quat2Vel(e, dq, 1.)
    Dx.qfrc_applied[:] = 0; Dx.qfrc_applied[:3] = 2e4 * (base_pin[:3] - Dx.qpos[:3]) - 1.5e3 * Dx.qvel[:3]; Dx.qfrc_applied[3:6] = 3e3 * e - 150 * Dx.qvel[3:6]
    mj.mj_step(M, Dx)
base_pin = D.qpos[:7].copy(); base_q = base_pin.copy()
out = {}
t_all = time.time()
# ---- step 2: rotate the hand to the planned release orientation (slerp), wrist position held
T_snap = wrist_T(D); p_snap = T_snap[:3, 3].copy(); R_snap = T_snap[:3, :3].copy()
R_plan = T_plan0[:3, :3]
rv = Rot.from_matrix(R_snap.T @ R_plan).as_rotvec()
ang_total = float(np.linalg.norm(rv))
g_snap = R_snap.T @ np.array([0, 0, -1.])
tgt = snapq[QA].copy()
q_arm = snapq[QA].copy()
inh0 = np.linalg.inv(T_snap) @ part_T(D)
NA = 2000; max_tilt = 0.; max_jump = 0.; prev = q_arm[RA].copy()
for s in range(NA):
    a = (s + 1) / NA
    R_t = R_snap @ Rot.from_rotvec(a * rv).as_matrix()
    T_t = np.eye(4); T_t[:3, 3] = p_snap; T_t[:3, :3] = R_t
    q_arm = ik_arm(q_arm, T_t, iters=4)
    tgt = snapq[QA].copy(); tgt[RA] = q_arm[RA]
    ctrl(D, tgt, LAST_CMD[FI], LAST_FF[FI])
    Tw = wrist_T(D); g_now = Tw[:3, :3].T @ np.array([0, 0, -1.])
    max_tilt = max(max_tilt, float(np.degrees(np.arccos(np.clip(g_now @ g_snap, -1, 1)))))
    max_jump = max(max_jump, float(np.abs(q_arm[RA] - prev).max())); prev = q_arm[RA].copy()
print('slerp done: total rotation deg', round(float(np.degrees(ang_total)), 2), 'max gravity tilt deg', round(max_tilt, 2), 'max joint step rad', round(max_jump, 5), 'wall', round(time.time() - t_all, 1), flush=True)
for s in range(1000):
    ctrl(D, tgt, LAST_CMD[FI], LAST_FF[FI])
inh1 = np.linalg.inv(wrist_T(D)) @ part_T(D)
drift_mm = float(np.linalg.norm(inh1[:3, 3] - inh0[:3, 3]) * 1e3)
drift_deg = float(np.degrees(np.linalg.norm(Rot.from_matrix(inh1[:3, :3] @ inh0[:3, :3].T).as_rotvec())))
out['step2'] = dict(total_rot_deg=round(float(np.degrees(ang_total)), 2), max_gravity_tilt_deg=round(max_tilt, 2),
                    max_joint_step_rad=round(max_jump, 5), in_hand_drift_mm=round(drift_mm, 3), in_hand_drift_deg=round(drift_deg, 3),
                    part_z_mm=round(float(D.qpos[TC.PART_ADR + 2] * 1e3), 2))
print('step2 hold', json.dumps(out['step2']), flush=True)
st0 = np.zeros(mj.mj_stateSize(M, SPEC)); mj.mj_getState(M, D, st0, SPEC)
json.dump(out, open('drop_scn2.json', 'w'), indent=1)
np.save('drop_scn2_state.npy', st0)
np.save('drop_scn2_tgt.npy', tgt)
print('saved', flush=True)
