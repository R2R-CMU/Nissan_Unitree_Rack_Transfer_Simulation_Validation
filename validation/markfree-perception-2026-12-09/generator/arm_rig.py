"""Compliant-arm rig (v3). Full recorded scene (scene.xml, the plant's model, timestep .004). Only the right arm (7
joints, actuators 29-35), the right Dex3 (7 joints, actuators 36-42) and the active part's free joint are dynamic.
Everything else (pelvis, legs, waist, left arm/hand, other parts) is held at the recorded state of the pick tick.
Torques: the plant's joint PD, tau = clip(kp (target - q) - kd qd, actuator force range), for the arm and fingers.
Targets: replay mode = the bus command of the recording (lag 1); robustness mode = IK of the wrist path (joint-space
smoothstep between IK solutions at the phase boundaries). kp/kd: arm = bus kp/kd at the pick tick; fingers = 4.2 g,
.052 sqrt(g) (onboard_recovery)."""
import os, tempfile
import numpy as np, mujoco
from scipy.spatial.transform import Rotation as Rot
TMP_DIR = os.environ.get('GEN_TMP', os.path.join(tempfile.gettempdir(), 'r2r_gen'))   # derived scene XMLs (mesh mode)

RUN = ('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
       'stock-posture3-gh-1373938591-head-wrist-rgbd-shipment')
ARM_ACT = np.arange(29, 36)
HAND_ACT = np.arange(36, 43)
DT = .004
S_LOCAL = np.array([.147, .055, 0.])
PHASES = ('reach_pre', 'enter', 'reach', 'close', 'lift', 'extract')
T_SETTLE, T_REACH_PRE, T_ENTER, T_REACH, T_CLOSE, T_LIFT, T_EXTRACT = .40, 1.55, 3.05, 4.25, 5.50, 6.50, 9.10
CLOSE_RAMP = .6

def smoothstep(u):
    return smooth(u)

def smooth(u):
    u = np.clip(u, 0., 1.); return 3 * u * u - 2 * u ** 3

def quat_wxyz(R):
    x = Rot.from_matrix(R).as_quat(); return np.array([x[3], x[0], x[1], x[2]])

def order_part(tr, k):
    ap = tr['active_part'][np.where(tr['order_index'] == k)[0][0]]
    return ap if isinstance(ap, str) and ap.startswith('part_') else f'part_{int(ap) + 1:02d}'

class ArmRig:
    def __init__(self, tick_order, part=None, hull_dir=None):
        """tick_order: recorded order index whose pick tick fixes the robot's non-arm state.
        hull_dir: mesh mode. The active part's collidable geoms are its hull set (a derived scene XML is written to
        TMP_DIR; the recorded RUN scene is not changed)."""
        self.tr = np.load(RUN + '/trajectory.npz', allow_pickle=True)
        self.bus = np.load(RUN + '/robot-bus.npz')
        tr = self.tr
        self.part = part or order_part(tr, tick_order)
        xml = RUN + '/scene.xml'
        if hull_dir:
            import scene as S
            os.makedirs(TMP_DIR, exist_ok=True)
            import hashlib
            tag = hashlib.md5(os.path.abspath(hull_dir).encode()).hexdigest()[:8]
            xml = S.hull_scene_xml(xml, hull_dir, self.part,
                                   os.path.join(TMP_DIR, f'{self.part}_{tag}_hulls_scene.xml'))
        self.M = M = mujoco.MjModel.from_xml_path(xml)
        M.opt.timestep = DT
        self.D = mujoco.MjData(M)
        self.Dk = mujoco.MjData(M)
        self.Dr = mujoco.MjData(M)
        ph, oi = tr['phase'], tr['order_index']
        idx = np.where((oi == tick_order) & np.isin(ph, PHASES))[0]
        self.idx = np.arange(idx[0], idx[-1] + 1)
        self.close_tick = np.where((oi == tick_order) & (ph == 'close'))[0][-1]
        qa = M.jnt_qposadr[M.actuator_trnid[:, 0]]
        da = M.jnt_dofadr[M.actuator_trnid[:, 0]]
        self.qa, self.da = qa, da
        self.aq, self.ad = qa[ARM_ACT], da[ARM_ACT]
        self.fq, self.fd = qa[HAND_ACT], da[HAND_ACT]
        pj = M.joint(self.part + '_free')
        self.pq = pj.qposadr.item(); self.pd_ = pj.dofadr.item()
        self.wrist = M.body('right_wrist_yaw_link').id
        self.pbody = M.body(self.part).id
        self.site = M.site('grasp_center').id
        self.dyn_q = np.r_[self.aq, self.fq, np.arange(self.pq, self.pq + 7)]
        self.dyn_v = np.r_[self.ad, self.fd, np.arange(self.pd_, self.pd_ + 6)]
        self.kin_q = np.setdiff1d(np.arange(M.nq), self.dyn_q)
        self.kin_v = np.setdiff1d(np.arange(M.nv), self.dyn_v)
        self.lim = M.actuator_actrange if False else M.jnt_actfrcrange[M.actuator_trnid[:, 0]]
        self.arm_lim = M.jnt_range[M.actuator_trnid[ARM_ACT, 0]]
        self.q_fixed = tr['qpos'][self.close_tick].copy()     # non-dynamic state of the pick tick
        self.cmd_base = self.bus['command'][self.close_tick - 1].copy()   # plant targets of the held joints
        self.kp_base = self.bus['kp'][self.close_tick - 1].copy()
        self.kd_base = self.bus['kd'][self.close_tick - 1].copy()
        # collisions off for robot parts that cannot reach the pocket (legs, pelvis, waist, left arm, target cart)
        for g in range(M.ngeom if os.environ.get('ARM_PRUNE', '0') == '1' else 0):
            bn = M.body(M.geom_bodyid[g]).name
            if bn.startswith(('left_', 'pelvis', 'torso', 'waist', 'right_hip', 'right_knee', 'right_ankle', 'target')):
                M.geom_contype[g] = 0; M.geom_conaffinity[g] = 0

    # ---- kinematics / IK ------------------------------------------------------------------------------------------
    def ik(self, p_site, R, seed, iters=60, qbase=None):
        M, d = self.M, self.Dk
        d.qpos[:] = self.q_fixed if qbase is None else qbase
        d.qpos[self.aq] = seed
        d.qvel[:] = 0
        jp = np.empty((3, M.nv)); jr = np.empty((3, M.nv))
        q = np.array(seed, float)
        for _ in range(iters):
            d.qpos[self.aq] = q
            mujoco.mj_kinematics(M, d); mujoco.mj_comPos(M, d)
            Rc = d.site_xmat[self.site].reshape(3, 3); pc = d.site_xpos[self.site]
            dp = p_site - pc
            omega = np.cross(Rc.T, R.T).sum(axis=0) * .5
            if np.linalg.norm(dp) < 5e-4 and np.linalg.norm(omega) < .01:
                break
            mujoco.mj_jacSite(M, d, jp, jr, self.site)
            J = np.vstack((jp[:, self.ad], .24 * jr[:, self.ad]))
            e = np.r_[dp, .24 * omega]
            dq = J.T @ np.linalg.solve(J @ J.T + 1.5e-4 * np.eye(6), e)
            q = np.clip(q + np.clip(dq, -.16, .16), self.arm_lim[:, 0] + .002, self.arm_lim[:, 1] - .002)
        # final error after the last update: position (m) and orientation (deg) of the site
        d.qpos[self.aq] = q
        mujoco.mj_kinematics(M, d)
        Rc = d.site_xmat[self.site].reshape(3, 3); pc = d.site_xpos[self.site]
        pos_err = float(np.linalg.norm(p_site - pc))
        ang_err = float(np.degrees(np.linalg.norm(Rot.from_matrix(Rc.T @ R).as_rotvec())))
        return q, pos_err, ang_err

    def phase_ticks(self, k):
        tr = self.tr; oi = tr['order_index']; ph = tr['phase']
        first = lambda p: np.where((oi == k) & (ph == p))[0][0]
        last = lambda p: np.where((oi == k) & (ph == p))[0][-1]
        s0 = first('reach_pre')
        return np.array([s0, last('reach_pre'), last('enter'), last('reach'), last('close'), last('lift'),
                         last('extract')], float)

    def wrist_pose(self, d):
        return d.xpos[self.wrist].copy(), d.xmat[self.wrist].reshape(3, 3).copy()

    def part_in_wrist(self, d):
        pw, Rw = self.wrist_pose(d)
        pp = d.xpos[self.pbody]; Rp = d.xmat[self.pbody].reshape(3, 3)
        return Rw.T @ (pp - pw), Rw.T @ Rp

    # ---- stepping -----------------------------------------------------------------------------------------------
    def row(self, d):
        """Trace row: part position + rotation, wrist position + rotation, grasp_center position (27 values)."""
        return np.r_[d.xpos[self.pbody], d.xmat[self.pbody], d.xpos[self.wrist], d.xmat[self.wrist],
                     d.site_xpos[self.site]]

    def _reset(self, q_start, v_start):
        d = self.D
        mujoco.mj_resetData(self.M, d)
        d.qpos[:] = q_start; d.qvel[:] = v_start
        mujoco.mj_forward(self.M, d)

    def _substep(self, tgt7, kp7, kd7, tgt_hand, kp_h, kd_h, kin_q_vals, kin_v_vals):  # noqa: unused by trial
        """One mj_step with the plant's joint PD on arm and hand; kinematic robot dofs written each substep."""
        d, M = self.D, self.M
        d.qpos[self.kin_q] = kin_q_vals
        d.qvel[self.kin_v] = kin_v_vals
        qa = d.qpos[self.aq]; va = d.qvel[self.ad]
        ta = kp7 * (tgt7 - qa) - kd7 * va
        ta = np.clip(ta, -self.lim[ARM_ACT, 1], self.lim[ARM_ACT, 1])
        qh = d.qpos[self.fq]; vh = d.qvel[self.fd]
        th = kp_h * (tgt_hand - qh) - kd_h * vh
        th = np.clip(th, -self.lim[HAND_ACT, 1], self.lim[HAND_ACT, 1])
        d.ctrl[:] = 0.
        d.ctrl[ARM_ACT] = ta
        d.ctrl[HAND_ACT] = th
        mujoco.mj_step(M, d)

    def _substep_all(self, tgt43, kp43, kd43, kin_q_vals, kin_v_vals):
        """Plant law on all 43 actuators (legs, waist, both arms, both hands): the non-dynamic joints are overwritten,
        but their torques still act on the dynamic chain through the robot's dynamics."""
        d, M = self.D, self.M
        d.qpos[self.kin_q] = kin_q_vals
        d.qvel[self.kin_v] = kin_v_vals
        qa = d.qpos[self.qa]; va = d.qvel[self.da]
        t = kp43 * (tgt43 - qa) - kd43 * va
        d.ctrl[:] = np.clip(t, self.lim[:, 0], self.lim[:, 1])
        mujoco.mj_step(M, d)

    def replay(self, k, phases=PHASES, all_pd=True, rec=None):
        """Calibration: replay order k's recorded bus commands (lag 1) through this rig. Returns (end error mm, deg).
        rec: optional list, receives the part's world position after every substep."""
        tr, bus = self.tr, self.bus
        idx = np.where((tr['order_index'] == k) & np.isin(tr['phase'], phases))[0]
        idx = np.arange(idx[0], idx[-1] + 1)
        q, v = tr['qpos'], tr['qvel']
        self._reset(q[idx[0]], v[idx[0]])
        n = int(round(.02 / DT))
        for i in idx[1:]:
            tgt = bus['command'][i - 1]; kp = bus['kp'][i - 1]; kd = bus['kd'][i - 1]
            for s in range(n):
                a = (s + 1) / n
                kq_vals = (1 - a) * q[i - 1, self.kin_q] + a * q[i, self.kin_q]
                kv_vals = v[i, self.kin_v]
                if all_pd:
                    self._substep_all(tgt, kp, kd, kq_vals, kv_vals)
                else:
                    self._substep(tgt[ARM_ACT], kp[ARM_ACT], kd[ARM_ACT], tgt[HAND_ACT], kp[HAND_ACT], kd[HAND_ACT],
                                  kq_vals, kv_vals)
                if rec is not None:
                    rec.append(self.row(self.D))
        # recorded reference at the last tick
        dr = self.Dr
        mujoco.mj_resetData(self.M, dr); dr.qpos[:] = q[idx[-1]]; mujoco.mj_forward(self.M, dr)
        pr, Rr = self.part_in_wrist(dr)
        ps, Rs = self.part_in_wrist(self.D)
        dpos = np.linalg.norm(ps - pr) * 1000
        drot = np.degrees(np.linalg.norm(Rot.from_matrix(Rr.T @ Rs).as_rotvec()))
        return float(dpos), float(drot)


def order_for_part(tr, part):
    """Recorded order index whose active part is `part` (first match with a close phase)."""
    ks = [k for k in np.unique(tr['order_index']) if k >= 0 and order_part(tr, k) == part]
    for k in ks:
        if np.any((tr['order_index'] == k) & (tr['phase'] == 'close')):
            return int(k)
    raise KeyError(part)


def ik_site(rig, p_site, R, seed, iters=60):
    return rig.ik(p_site, R, seed, iters)


def trial(rig, entry, pert, tick_order, use_delta=True, bus_hand=False, settle=True, seat_vel=False, rec=None,
          slip_lim=.010, rot_lim=10., lift_lim=.020, drop_lim=.030, seat=None, full_rot=False):
    """seat (mesh mode): (pos, R) world pose of the part at the start instead of the recorded one.
    full_rot: the pick and wrist are built from the observed FULL part rotation (a tilted seat); the default builds
    them from the observed yaw only (box mode, flat seats)."""
    return _trial(rig, entry, pert, tick_order, use_delta, bus_hand, settle, seat_vel, rec, slip_lim, rot_lim,
                  lift_lim, drop_lim, seat, full_rot)


def _grasp_in_wrist(rig, D, gp_part):
    """Grasp point (part-frame point gp_part, attached to the part) in the wrist frame. Used for grasp_slip_*."""
    pw, Rw = rig.wrist_pose(D)
    pp = D.xpos[rig.pbody]; Rp = D.xmat[rig.pbody].reshape(3, 3)
    return Rw.T @ (pp + Rp @ gp_part - pw)


def _trial(rig, entry, pert, tick_order, use_delta, bus_hand, settle, seat_vel, rec,
           slip_lim, rot_lim, lift_lim, drop_lim, seat, full_rot):
    """Close / lift / extract on the RECORDED clock of `tick_order` (the phase ends are the recorded ticks: t = 0.4 +
    (tick - reach_pre start) x 0.02). Robot start state = recorded state at the reach_pre start, velocities as recorded
    (seat_vel=True) or zero. Seat = recorded part pose there (full quaternion, rebuilt from its yaw perturbation).
    Arm: recorded arm command (+ IK offset to OUR pick at each phase boundary when use_delta). Hand: closure ramp
    x shut with the pipeline's finger gains (4.2 g / .052 sqrt(g)) unless bus_hand (recorded hand commands).
    Non-arm robot joints: recorded state and recorded command. All 43 actuators under the plant's PD law.

    Metrics, as the plant scores them (onboard_score.py / plant_slip.py), within the carry window of the rig:
      slip_end / rot_end: part pose in the wrist frame, close end -> extract end (plant_slip.py definition);
      slip_max / rot_max: maximum over the same window (continuous, reported);
      lift_mm: max rise of the part above its height at the first right-hand contact, up to the extract end
        (onboard_score's `lift`); dz_lift_end_mm: rise at the lift end (the rig's old lift test, reported only);
      dropped: floor contact, or the part below its close-end height by drop_lim.
    Pass: lift_mm >= lift_lim, extracted (dx <= -250 mm), not dropped, slip_end <= slip_lim, rot_end <= rot_lim."""
    M, D = rig.M, rig.D
    g = float(entry['gain']); KPf, KDf = 4.2 * g, .052 * np.sqrt(g)
    shut = np.asarray(entry['shut'], float)
    site_p = np.asarray(entry['site'], float); Wp = np.asarray(entry['wrist'], float)
    q_rec, v_rec = rig.tr['qpos'], rig.tr['qvel']
    cmd, kpr, kdr = rig.bus['command'], rig.bus['kp'], rig.bus['kd']
    s0, e_rp, e_en, e_re, e_cl, e_li, e_ex = rig.phase_ticks(tick_order)
    def t_of(tk):
        return T_SETTLE + (tk - s0) * .02
    def tick_at(t):
        return s0 + (t - T_SETTLE) / .02
    def base_q(tk):
        tk = float(np.clip(tk, 0, len(q_rec) - 2))
        i0 = int(np.floor(tk)); a = tk - i0
        return i0, a, (1 - a) * q_rec[i0] + a * q_rec[i0 + 1]
    def cmd_arm(tk):
        i = int(np.clip(np.floor(tk), 0, len(cmd) - 1))
        return cmd[i][ARM_ACT]
    rec_p = q_rec[int(s0)][rig.pq:rig.pq + 3].copy()
    rec_q = q_rec[int(s0)][rig.pq + 3:rig.pq + 7]                    # wxyz
    rec_R = Rot.from_quat([rec_q[1], rec_q[2], rec_q[3], rec_q[0]]).as_matrix()
    if seat is not None:
        rec_p = np.asarray(seat[0], float).copy(); rec_R = np.asarray(seat[1], float).copy()
    pos0 = rec_p + np.array([pert['dx'], pert['dy'], 0.])
    R0 = Rot.from_euler('z', pert['dyaw']).as_matrix() @ rec_R        # full recorded orientation, yaw perturbed
    mujoco.mj_resetData(M, D)
    D.qpos[:] = q_rec[int(s0)]; D.qvel[:] = rig.tr['qvel'][int(s0)] if seat_vel else 0.
    D.qpos[rig.pq:rig.pq + 3] = pos0
    D.qpos[rig.pq + 3:rig.pq + 7] = quat_wxyz(R0)
    mujoco.mj_forward(M, D)
    kin_idx = rig.kin_q; kinv_idx = rig.kin_v
    def apply(t, arm_q, hand, tk=None):
        tk = tick_at(t) if tk is None else tk
        i0, a, qk = base_q(tk)
        i0 = int(np.clip(i0, 0, len(cmd) - 1))
        tg = cmd[i0].copy(); kp = kpr[i0].copy(); kd = kdr[i0].copy()
        tg[ARM_ACT] = arm_q
        if not bus_hand:
            kp[HAND_ACT] = KPf; kd[HAND_ACT] = KDf; tg[HAND_ACT] = hand
        rig._substep_all(tg, kp, kd, qk[kin_idx], v_rec[i0][kinv_idx])
    t_rp, t_en, t_re, t_cl, t_li, t_ex = t_of(e_rp), t_of(e_en), t_of(e_re), t_of(e_cl), t_of(e_li), t_of(e_ex)
    if settle:                     # hold the recorded state and command of the start tick (no jump from tick 0)
        for kk in range(int(round(T_SETTLE / DT))):
            apply(kk * DT, cmd_arm(s0), np.zeros(7), tk=s0)
    pb = rig.pbody
    obs_pos = D.xpos[pb].copy(); obs_R = D.xmat[pb].reshape(3, 3).copy()
    obs_yaw = np.arctan2(obs_R[1, 0], obs_R[0, 0])
    Rz = obs_R if full_rot else Rot.from_euler('z', obs_yaw).as_matrix()
    pick = obs_pos + Rz @ site_p + pert['e']
    Rw = Rz @ Wp
    bnd = [(t_rp, e_rp, pick + np.array([-.215, 0, .048])),
           (t_en, e_en, pick + np.array([-.215 + .175, 0, .048])),
           (t_re, e_re, pick),
           (t_cl, e_cl, pick),                      # hold the pick through the close (the arm lags 6-12 mm and catches up during the ramp)
           (t_li, e_li, pick + np.array([0, 0, .041])),
           (t_ex, e_ex, pick + np.array([-.29, 0, .042]))]
    Dt = [T_SETTLE]; Ds = [np.zeros(7)]; iks = []; iks_ang = []
    for tb, tk, p in bnd:
        Q, res, ang = rig.ik(p, Rw, cmd_arm(tk), qbase=base_q(tk)[2])
        Dt.append(tb); Ds.append(Q - cmd_arm(tk)); iks.append(round(1000 * res, 2)); iks_ang.append(round(ang, 2))
    Dt = np.array(Dt); Ds = np.array(Ds)
    track_re = None; track_cl = None
    ds_max_deg = float(np.degrees(np.abs(Ds).max()))
    def delta(t):
        if t <= Dt[0]:
            return Ds[0]
        j = int(np.searchsorted(Dt, t, side='right') - 1)
        if j >= len(Dt) - 1:
            return Ds[-1]
        u = (t - Dt[j]) / (Dt[j + 1] - Dt[j])
        return Ds[j] + (Ds[j + 1] - Ds[j]) * smooth(u)
    hand_g = np.array([M.body(b).name.startswith('right_hand_') for b in M.geom_bodyid])
    part_g = M.geom_bodyid == pb
    floor_g = M.geom('floor').id
    ref = None; slip_max = 0.; rot_max = 0.; z_close = None; z_min = np.inf
    gref = None; gp_part = None; gslip_max = 0.; gslip_end = 0.     # grasp-point slip (reported, not gated)
    touch_z = None; lift_mm = 0.; floor_hit = False; dz_lift_end = None
    x_obs = obs_pos[0]; z_obs = obs_pos[2]
    n = int(round((t_ex - T_SETTLE) / DT))
    for kk in range(n + 1):
        t = T_SETTLE + kk * DT
        cl = smooth((t - t_re) / CLOSE_RAMP) if t >= t_re else 0.
        arm_q = cmd_arm(tick_at(t)) + (delta(t) if use_delta else 0.)
        apply(t, arm_q, cl * shut)
        if rec is not None:
            rec.append(rig.row(D))
        if track_re is None and abs(t - t_re) < DT / 2 + 1e-9:
            track_re = 1000 * float(np.linalg.norm(D.site_xpos[rig.site] - pick))
        if track_cl is None and abs(t - t_cl) < DT / 2 + 1e-9:
            track_cl = 1000 * float(np.linalg.norm(D.site_xpos[rig.site] - pick))
        for ci in range(D.ncon):
            ct = D.contact[ci]
            a_, b_ = ct.geom1, ct.geom2
            if (part_g[a_] and hand_g[b_]) or (part_g[b_] and hand_g[a_]):
                if touch_z is None:
                    touch_z = D.xpos[pb][2]
            if (part_g[a_] and b_ == floor_g) or (part_g[b_] and a_ == floor_g):
                floor_hit = True
        if touch_z is not None:
            lift_mm = max(lift_mm, D.xpos[pb][2] - touch_z)
        if ref is None and t >= t_cl - DT / 2:
            ref = rig.part_in_wrist(D); z_close = D.xpos[pb][2]
            gp_part = D.xmat[pb].reshape(3, 3).T @ (D.site_xpos[rig.site] - D.xpos[pb])   # grasp point, part frame
            gref = _grasp_in_wrist(rig, D, gp_part)
        if ref is not None:
            cur = rig.part_in_wrist(D)
            dp = np.linalg.norm(cur[0] - ref[0])
            dr = np.degrees(np.linalg.norm(Rot.from_matrix(ref[1].T @ cur[1]).as_rotvec()))
            slip_max = max(slip_max, dp); rot_max = max(rot_max, dr)
            dg = float(np.linalg.norm(_grasp_in_wrist(rig, D, gp_part) - gref))
            gslip_max = max(gslip_max, dg)
            z_min = min(z_min, D.xpos[pb][2])
            slip_end, rot_end = dp, dr; gslip_end = dg
        if t >= t_li and dz_lift_end is None:
            dz_lift_end = D.xpos[pb][2] - z_obs
    dx = D.xpos[pb][0] - x_obs
    extracted = bool(dx <= -.25)
    dropped = bool(floor_hit or (z_close is not None and z_min < z_close - drop_lim))
    lifted = bool(lift_mm >= lift_lim)
    slip_end_ok = slip_end <= slip_lim; rot_end_ok = rot_end <= rot_lim
    ok = bool(lifted and extracted and not dropped and slip_end_ok and rot_end_ok)
    return dict(ok=ok, lifted=lifted, extracted=extracted, dropped=dropped,
                lift_mm=round(1000 * lift_mm, 2), dz_lift_end_mm=round(1000 * dz_lift_end, 2),
                slip_end_mm=round(1000 * slip_end, 2), rot_end_deg=round(float(rot_end), 2),
                slip_max_mm=round(1000 * slip_max, 2), rot_max_deg=round(float(rot_max), 2),
                grasp_slip_end_mm=round(1000 * gslip_end, 2), grasp_slip_max_mm=round(1000 * gslip_max, 2),
                dx_mm=round(1000 * dx, 1), dz_mm=round(1000 * (D.xpos[pb][2] - z_obs), 1),
                ds_max_deg=round(ds_max_deg, 2), ik_resid_mm=iks, ik_ang_deg=iks_ang,
                track_re_mm=round(track_re, 2), track_cl_mm=round(track_cl, 2))


def settle_part(rig, tick_order, seconds=1.5, gain=1.6):
    """Mesh mode: the active part is released at its recorded start pose (robot held as in trial's settle: recorded
    arm command at the start tick, hand target 0 at the pipeline's gain) and falls to its own rest in the pocket.
    Returns (pos, R, speed_m_s, tilt_deg, rot_from_recorded_deg): world pose of the part body after `seconds`, its
    residual linear speed, the angle between its z axis and world z, and the rotation angle from the recorded pose.
    Used as the seat for the corridor and the trials."""
    M, D = rig.M, rig.D
    i0 = int(rig.phase_ticks(tick_order)[0])
    mujoco.mj_resetData(M, D)
    D.qpos[:] = rig.tr['qpos'][i0]; D.qvel[:] = 0.
    mujoco.mj_forward(M, D)
    g = float(gain); KPf, KDf = 4.2 * g, .052 * np.sqrt(g)
    tg = rig.bus['command'][i0].copy(); kp = rig.bus['kp'][i0].copy(); kd = rig.bus['kd'][i0].copy()
    tg[HAND_ACT] = 0.; kp[HAND_ACT] = KPf; kd[HAND_ACT] = KDf
    qk = rig.tr['qpos'][i0]; vk = rig.tr['qvel'][i0]
    for _ in range(int(round(seconds / DT))):
        rig._substep_all(tg, kp, kd, qk[rig.kin_q], vk[rig.kin_v])
    pb = rig.pbody
    R = D.xmat[pb].reshape(3, 3).copy(); pos = D.xpos[pb].copy()
    speed = float(np.linalg.norm(D.qvel[rig.pd_:rig.pd_ + 3]))
    wspeed = float(np.linalg.norm(D.qvel[rig.pd_ + 3:rig.pd_ + 6]))
    if speed > 5e-3 or wspeed > 0.05:
        print(f'WARNING settle_part: part not at rest after {seconds} s (v {speed:.4f} m/s, w {wspeed:.4f} rad/s)', flush=True)
    rec = rig.tr['qpos'][i0]
    qw = rec[rig.pq + 3:rig.pq + 7]
    R_rec = Rot.from_quat([qw[1], qw[2], qw[3], qw[0]]).as_matrix()
    cosang = np.clip((np.trace(R_rec.T @ R) - 1) / 2, -1, 1)
    tilt = float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))
    return pos, R, speed, tilt, float(np.degrees(np.arccos(cosang)))
