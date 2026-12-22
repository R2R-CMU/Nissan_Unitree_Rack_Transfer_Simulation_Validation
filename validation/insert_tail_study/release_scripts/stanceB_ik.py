"""Gate 1 (stance B): can the release hand pose be reached from stance B (pelvis yaw 20 deg, waist roll -0.20 rad fixed) with the
waist yaw/pitch and the right arm inside the limits with a 0.03 rad margin? Damped least squares on the wrist yaw body pose.
Reference: the current stance. Scratch."""
import json
exec(open('drop_scn2.py').read().split('# ---- step 2')[0])
REL_STATE = np.load('drop_scn2_state.npy')
mj.mj_setState(M, D, REL_STATE, SPEC); mj.mj_forward(M, D)
T_REL = wrist_T(D).copy()
JN = ['waist_yaw_joint', 'waist_pitch_joint', 'right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint',
      'right_elbow_joint', 'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint']
qadr = [M.jnt_qposadr[M.joint(n).id] for n in JN]; dadr = [M.jnt_dofadr[M.joint(n).id] for n in JN]
lims = np.array([M.jnt_range[M.joint(n).id] for n in JN]); MARG = 0.03
def set_base(yaw_deg, base_xy):
    D.qpos[:3] = [base_xy[0], base_xy[1], 0.7754]
    q = Rot.from_euler('z', yaw_deg, degrees=True).as_quat()
    D.qpos[3:7] = [q[3], q[0], q[1], q[2]]
    D.qpos[M.jnt_qposadr[M.joint('waist_roll_joint').id]] = -0.20
def ik(q0, target):
    q = np.array(q0, float)
    for it in range(300):
        for i, a in enumerate(qadr): D.qpos[a] = q[i]
        mj.mj_forward(M, D)
        Tw = wrist_T(D)
        ep = target[:3, 3] - Tw[:3, 3]; er = Rot.from_matrix(target[:3, :3] @ Tw[:3, :3].T).as_rotvec()
        if np.linalg.norm(ep) < 1e-4 and np.linalg.norm(er) < 1e-3: break
        jp = np.zeros((3, M.nv)); jr = np.zeros((3, M.nv)); mj.mj_jacBody(M, D, jp, jr, TC.WRIST_YAW)
        J = np.vstack([jp, jr])[:, dadr]
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), np.r_[ep, er])
        q = np.clip(q + np.clip(dq, -0.05, 0.05), lims[:, 0] + MARG, lims[:, 1] - MARG)
    for i, a in enumerate(qadr): D.qpos[a] = q[i]
    mj.mj_forward(M, D); Tw = wrist_T(D)
    return q, float(np.linalg.norm(target[:3, 3] - Tw[:3, 3]) * 1e3), float(np.degrees(np.linalg.norm(Rot.from_matrix(target[:3, :3] @ Tw[:3, :3].T).as_rotvec()))), it
q_now = np.array([D.qpos[a] for a in qadr])
out = {}
for name, yaw, xy in (('current_stance', float(np.degrees(2 * np.arctan2(D.qpos[6], D.qpos[3]))), (D.qpos[0], D.qpos[1])), ('stance_B_x-0.40', 20.0, (-0.40, 0.0)), ('stance_B_x-0.38', 20.0, (-0.38, 0.0))):
    set_base(yaw, xy)
    q0 = q_now.copy(); q0[0] = 0.0; q0[1] = 0.0
    q, pe, oe, it = ik(q0, T_REL)
    marg = float(min(np.min(q - lims[:, 0]), np.min(lims[:, 1] - q)))
    out[name] = dict(base_xy=[round(float(x), 3) for x in xy], yaw_deg=round(yaw, 2), pos_err_mm=round(pe, 3), orient_err_deg=round(oe, 3),
                     iters=it, min_joint_margin_rad=round(marg, 4), q=[round(float(x), 4) for x in q], joints=JN)
    print(name, {k: v for k, v in out[name].items() if k != 'q'}, flush=True)
json.dump(out, open('stanceB_ik.json', 'w'), indent=1)
