"""Take-over law with a precomputed ramp table (leg reference, feedforward u0, gain K, null-space map N, Bpinv per 0.1 s).

Interface:
  law = TableLaw(model, table_path, wrist_body, part_kg)
  law.start(t_take, joints43, imu_quat)            # take-over tick: measured joints and IMU attitude
  tau = law.step(t, joints43, rates43, imu_quat, gyro)   # 12 leg torques (actuator order = standlqr.LEG_NAMES), per 1 ms tick
  law.status: dict(guard, slip_flags, slip_max_mm, sat, I)
Uses only encoders (joints, rates), the IMU quaternion and the gyro. The table (planner-convention ramp, slerp attitude, the
arm at the carry posture) is the reference; the measured arm gravity difference from the carry posture is added each tick.
Pure except for the integral and the flags. Table time 0 is the take-over tick (the table is built from the arrival state).
"""
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot
from . import standlqr as LQ

# Runner contract for a LawInputError (coordinator decision), implemented by TakeoverSupervisor:
#  - send the last finite torque, for at most HOLD_LAST_TICKS ticks;
#  - if finite inputs come back within that time, the law goes on (the switch back);
#  - otherwise switch to the run-1 hold law (standhold), built at the last finite state; the arm stops where it is; the reason goes
#    into the log;
#  - if the hold law gets no finite inputs either, the run is a failure and ends with that reason.
#  Zero torque is never sent as a reaction; only at the very end of a run.
#  Build deadline: the runner sets a deadline on BuildHandle.result(timeout); a missed deadline is a failure of the build, not a wait.
HOLD_LAST_TICKS = 20


class TakeoverSupervisor:
    """Per-tick decision for the runner, implementing the contract above. tick() returns (mode, torque, reason):
    'law' (torque from the law), 'hold_last' (last finite torque, at most HOLD_LAST_TICKS ticks), 'switch' (the runner switches to
    the standhold hold law, built at the last finite state, and stops the arm where it is), 'failed' (run ends with the reason)."""

    def __init__(self, law, hold_ticks=HOLD_LAST_TICKS):
        self.law = law
        self.hold_ticks = int(hold_ticks)
        self.last_tau = None
        self.bad = 0
        self.mode = 'law'
        self.reason = ''

    def tick(self, t, joints43, rates43, imu_quat, gyro, t_ref=None):
        if self.mode in ('switch', 'failed'):
            return self.mode, None, self.reason
        try:
            tau = self.law.step(t, joints43, rates43, imu_quat, gyro, t_ref=t_ref)
        except LawInputError as e:
            self.bad += 1
            if self.last_tau is not None and self.bad <= self.hold_ticks:
                return 'hold_last', self.last_tau, str(e)
            self.mode = 'switch'
            self.reason = ('no finite torque yet' if self.last_tau is None else
                           'law inputs not finite for %d ticks' % self.bad) + ': ' + str(e)
            return 'switch', None, self.reason
        self.bad = 0
        self.last_tau = np.array(tau, float)
        self.mode = 'law'
        return 'law', self.last_tau, ''

    def hold_failed(self, reason):
        """Called by the runner when the standhold hold law also gets no finite inputs: the run is a failure."""
        self.mode = 'failed'
        self.reason = str(reason)
        return 'failed', None, self.reason


class LawInputError(RuntimeError):
    """Raised by TableLaw.step on a non-finite sensor input or output. The integral is left unchanged; guard_ok is set False."""


SLIP_FLAG_MM = 3.0       # per-foot pelvis disagreement that counts as a slip flag (same as standhold)

DT = 0.001


def _prot(rpy):                    # planner convention: Rot.from_euler('zyx', [yaw, pitch, roll])
    return Rot.from_euler('zyx', [rpy[2], rpy[1], rpy[0]])


class TableLaw:
    def __init__(self, model, table_path, wrist_body, part_kg):
        self.m = model
        tb = table_path if isinstance(table_path, dict) else np.load(table_path, allow_pickle=True)   # path or build_table dict
        self.t = np.asarray(tb['t'], float)
        self.pel = np.asarray(tb['pel'], float)            # xyz + planner rpy
        self.legs = np.asarray(tb['legs'], float)
        self.u0 = np.asarray(tb['u0'], float)
        self.Kp = np.asarray(tb['Kp'], float)               # (n, 12, 14) gains on [e, edot, I] (pelvis coordinates)
        self.M = np.asarray(tb['M'], float)                 # (n, 12, 18) arm gravity map Bpinv N^T (basis-free)
        self.V = np.asarray(tb['V'], float)                 # (n, 6, 12+3) pelvis-rate map from the encoder rates and gyro, per row
        self.arm_carry = np.asarray(tb['arm_carry'], float)
        self.wy_carry = float(tb['wy_carry'])
        self.q0 = np.asarray(tb['q0'], float)
        self.part_kg = part_kg
        self.wrist = wrist_body
        self.qadr = np.array([model.joint(n).qposadr[0] for n in LQ.LEG_NAMES])
        self.dofs = np.r_[0:6, [model.joint(n).dofadr[0] for n in LQ.LEG_NAMES]]
        self.ARMQ = [model.joint(n).qposadr[0] for n in LQ.ARM_NAMES]
        self.WY = model.joint('waist_yaw_joint').qposadr[0]
        self.lim = np.array([model.jnt_actfrcrange[model.joint(n).id][1] for n in LQ.LEG_NAMES])
        self.t0 = None
        self.I = np.zeros(2)
        self.u_prev = None
        self.blend_s = 0.5
        self._imu_wxyz = np.array([1.0, 0.0, 0.0, 0.0])
        self.blend_off = None
        self.data = mj.MjData(model)
        self.status = dict(guard=None, margin=None, guard_ok=None, slip_mm=None, slip_flags=0, slip_max_mm=None, sat=0)
        # guard: CoP margin of the exact CoM over the support hull (log only, no control change); slip: per-foot pelvis disagreement
        self.lastz = None

    def _row(self, tau):
        """Linear interpolation between 0.1 s rows (clamped at the ends)."""
        tau = float(np.clip(tau, self.t[0], self.t[-1]))
        i = int(np.searchsorted(self.t, tau, side='right') - 1)
        i = min(max(i, 0), len(self.t) - 2)
        w = (tau - self.t[i]) / (self.t[i + 1] - self.t[i])
        lerp = lambda a: (1 - w) * a[i] + w * a[i + 1]
        return dict(pel=lerp(self.pel), legs=lerp(self.legs), u0=lerp(self.u0), Kp=lerp(self.Kp), M=lerp(self.M), V=lerp(self.V))

    def check_expected(self, joints43, imu_quat, tol_joint=5e-3, tol_att_deg=0.2):
        """Compares the measured take-over state with the table's assumed state (q0). Returns a list of reasons (empty = match).
        The pelvis position is NOT checked here: the law has no absolute pelvis measurement (only the relative estimate)."""
        reasons = []
        dj = float(np.abs(np.asarray(joints43, float) - self.q0[7:50]).max())
        if not dj < tol_joint:                              # NaN fails the check
            reasons.append('joints differ by %.4f rad (limit %.4f)' % (dj, tol_joint))
        R_now = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])
        R_exp = Rot.from_quat([self.q0[4], self.q0[5], self.q0[6], self.q0[3]])
        da = float(np.degrees((R_exp.inv() * R_now).magnitude()))
        if not da < tol_att_deg:
            reasons.append('pelvis attitude differs by %.3f deg (limit %.2f)' % (da, tol_att_deg))
        return reasons

    def start(self, t_take, joints43, imu_quat, u_prev=None, blend_s=0.5, expect=False):
        if expect:
            reasons = self.check_expected(joints43, imu_quat)
            if reasons:
                raise RuntimeError('take-over check failed: ' + '; '.join(reasons))
        if not blend_s > 0:
            raise ValueError('blend_s must be positive')
        if u_prev is not None and not np.all(np.isfinite(np.asarray(u_prev, float))):
            raise ValueError('u_prev not finite')
        self.t0 = float(t_take)
        self.u_prev = None if u_prev is None else np.clip(np.asarray(u_prev, float), -self.lim, self.lim)
        self.blend_s = float(blend_s)
        self.blend_off = None
        self.I = np.zeros(2)                                   # fresh integral and saturation count on every start
        self.status.update(guard=None, margin=None, guard_ok=None, slip_mm=None, slip_flags=0, slip_max_mm=None, I=self.I.copy(), sat=0)   # no stale state
        self.status['sat'] = 0
        q = np.asarray(joints43, float)
        self.R_take = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])
        self.ank0 = LQ.ankle_rel(self.m, self.qadr, q[self.qadr - 7])
        self.R_arr = _prot(self.pel[0, 3:6])                # table start attitude (arrival)

    def _ref(self, tau):
        r = self._row(tau)
        p_rel = r['pel'][:3] - self.pel[0, :3]              # displacement of the reference from the take-over pose
        R_ref = _prot(r['pel'][3:6])
        a_rel = (self.R_arr.inv() * R_ref).as_rotvec()     # attitude reference relative to the arrival attitude
        return r, p_rel, a_rel

    def step(self, t, joints43, rates43, imu_quat, gyro, t_ref=None):
        """t_ref: reference time (defaults to t). The blend and all time-based terms stay on t; only the reference lookup uses
        t_ref, so a monitor can freeze the reference while the blend keeps running on real time (None = same as t)."""
        for name, v in (('joints', joints43), ('rates', rates43), ('imu quaternion', imu_quat), ('gyro', gyro)):
            if not np.all(np.isfinite(np.asarray(v, float))):
                self.status.update(guard_ok=False, guard='non-finite %s' % name)
                raise LawInputError('non-finite %s at t=%.3f' % (name, float(t)))
        if float(np.linalg.norm(np.asarray(imu_quat, float))) < 1e-9:
            self.status.update(guard_ok=False, guard='zero imu quaternion')
            raise LawInputError('zero imu quaternion at t=%.3f' % float(t))
        tau = float(t) - self.t0
        q = np.asarray(joints43, float)
        R_now = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])
        self._imu_wxyz = np.asarray(imu_quat, float)
        r_now = LQ.ankle_rel(self.m, self.qadr, q[self.qadr - 7])
        pos, att = LQ.pelvis_estimate(self.ank0, self.R_take, R_now, r_now)     # displacement from take-over, measured
        tau_ref = (float(t) if t_ref is None else float(t_ref)) - self.t0
        r, p_ref, a_ref = self._ref(tau_ref)
        e = np.r_[pos - p_ref, att - a_ref]                 # pelvis error (xyz, rotvec) relative to the reference
        self._monitor(pos, q, R_now, r_now)
        y = np.r_[np.asarray(rates43, float)[self.dofs[6:] - 6], np.asarray(gyro, float)]
        edot = r['V'] @ y                                   # pelvis rate with the row's own geometry
        x = np.r_[e, edot, self.I]
        du = -r['Kp'] @ x
        # measured arm gravity relative to the carry posture (encoders only)
        qfull_ref = self.m.qpos0.copy()
        qfull_ref[self.qadr] = r['legs']
        qfull_ref[0:3] = self.pel[0, :3] + p_ref
        qfull_meas = qfull_ref.copy()
        qfull_meas[self.ARMQ] = q[np.array(self.ARMQ) - 7]
        qfull_meas[self.WY] = q[self.WY - 7]
        qfull_ref[self.ARMQ] = self.arm_carry
        qfull_ref[self.WY] = self.wy_carry
        bm = self._bias(qfull_meas)
        br = self._bias(qfull_ref)
        u_arm = r['M'] @ (bm - br)[self.dofs]
        raw = r['u0'] + u_arm + du
        if self.blend_off is None and self.u_prev is not None:
            self.blend_off = self.u_prev - raw            # take-over step: the law starts at the previous torque
        if self.blend_off is not None:
            raw = raw + self.blend_off * min(1.0, max(0.0, 1.0 - tau / self.blend_s))   # offset decays to zero over blend_s
        if not np.all(np.isfinite(raw)):
            self.status.update(guard_ok=False, guard='non-finite output')
            raise LawInputError('non-finite torque output at t=%.3f' % float(t))
        tot = np.clip(raw, -self.lim, self.lim)
        saturated = bool(np.any(np.abs(raw) > self.lim))
        if saturated:
            self.status['sat'] += 1
        else:
            self.I = self.I + DT * e[0:2]                  # equals N[0:2] z of the row basis: pelvis integral
        self.status['I'] = self.I.copy()
        self.lastz = e.copy()
        return tot

    def _monitor(self, pos, q, R_now, r_now):
        """Status only (no control change). Guard: exact CoM (with the part at the wrist) over the support hull at the estimated
        absolute pelvis (take-over pose of the assumed state plus the relative estimate) and the IMU attitude. Slip: each foot gives
        its own pelvis position; the disagreement (xy) above SLIP_FLAG_MM counts as a flag."""
        pf = self.R_take.apply(self.ank0) - R_now.apply(r_now)           # per-foot pelvis positions (relative)
        slip = 1e3 * float(np.linalg.norm(pf[0, :2] - pf[1, :2]))
        if not np.isfinite(slip):
            self.status.update(slip_mm=None, guard_ok=False, margin=None, guard='non-finite input')
            return
        self.status['slip_mm'] = slip
        self.status['slip_max_mm'] = slip if self.status['slip_max_mm'] is None else max(self.status['slip_max_mm'], slip)
        if slip > SLIP_FLAG_MM:
            self.status['slip_flags'] += 1
        d = self.data
        absxyz = self.q0[0:3] + pos
        d.qpos[:50] = np.r_[absxyz, self._imu_wxyz, np.asarray(q, float)]
        mj.mj_kinematics(self.m, d); mj.mj_comPos(self.m, d)
        pel = self.m.body('pelvis').id; mtot = self.m.body_subtreemass[pel]
        com = d.subtree_com[pel].copy()
        com = (com * mtot + self.part_kg * d.xpos[self.wrist]) / (mtot + self.part_kg)
        hp = LQ.hull_halfplanes(LQ.contact_points_xy(self.m, d, LQ.FOOT_BODIES))
        margin = float(LQ.margin_fraction(com[:2], hp))
        if not (np.all(np.isfinite(com)) and np.isfinite(margin)):
            self.status.update(margin=None, guard_ok=False, guard='non-finite CoM')   # NaN arm encoder: refuse, never pass
            return
        self.status['margin'] = margin
        self.status['guard_ok'] = bool(margin >= 1.25)
        self.status['guard'] = True

    def allow_entry(self):
        """Runner's question before the arm goes into the slot: (True, '') only if the last tick passed the CoP guard and the
        feet agreed within SLIP_FLAG_MM. Otherwise (False, reason). Status is from the last step."""
        st = self.status
        if st.get('guard_ok') is None:
            return False, 'no monitor tick yet'
        if not st['guard_ok']:
            if st.get('margin') is None:
                return False, 'monitor input not finite (%s)' % st.get('guard')
            return False, 'CoP margin %.2f below 1.25' % st['margin']
        if st['slip_mm'] > SLIP_FLAG_MM:
            return False, 'feet disagree by %.1f mm (limit %.1f)' % (st['slip_mm'], SLIP_FLAG_MM)
        return True, ''

    def _bias(self, qpos):
        d = mj.MjData(self.m)
        d.qpos[:] = qpos
        mj.mj_forward(self.m, d)
        return np.array(LQ._bias(self.m, qpos, None)[0]).ravel()


# ---- take-over table built from sensors (sensor-based version of tmp/bodyhold/build_fast.py) ----

def prpy(R):
    """Planner rpy (roll, pitch, yaw) of a rotation: inverse of _prot."""
    return np.array(R.as_euler('zyx')[::-1])


def _quat_wxyz(R):
    e = R.as_quat()
    return np.array([e[3], e[0], e[1], e[2]])


def leg_ik_warm(model, data, qbase, pos_t, rot_t, x0, qadr, dofadr, lo, hi, steps=4, tol=1e-9):
    """Warm-started Gauss-Newton on the two ankle-roll bodies (position and orientation), analytic Jacobian.
    Residual and sign as in reach.leg_ik (position minus target; rotvec of target^-1 * current). Returns (legs, max residual)."""
    FB = [model.body(b).id for b in LQ.FOOT_BODIES]
    nv = model.nv
    q = np.array(qbase, float); x = np.clip(np.asarray(x0, float), lo, hi)
    rmax = np.inf
    for _ in range(steps):
        q[qadr] = x; data.qpos[:] = q
        mj.mj_kinematics(model, data); mj.mj_comPos(model, data)
        res = []; J = []
        for i, b in enumerate(FB):
            Rb = Rot.from_matrix(data.xmat[b].reshape(3, 3))
            jp = np.zeros((3, nv)); jr = np.zeros((3, nv))
            mj.mj_jacBody(model, data, jp, jr, b)
            res.append(data.xpos[b] - pos_t[i]); res.append((rot_t[i].inv() * Rb).as_rotvec())
            J.append(jp[:, dofadr]); J.append(rot_t[i].inv().as_matrix() @ jr[:, dofadr])
        r = np.concatenate(res); Jm = np.vstack(J)
        rmax = float(np.abs(r).max())
        if rmax < tol:
            break
        dx = np.linalg.lstsq(Jm, -r, rcond=None)[0]
        x = np.clip(x + dx, lo, hi)
    # residual at the returned solution (the loop's last residual is from before the final update)
    q[qadr] = x; data.qpos[:] = q
    mj.mj_kinematics(model, data)
    rmax = max(float(np.abs(data.xpos[b] - pos_t[i]).max()) for i, b in enumerate(FB))
    rmax = max(rmax, max(float(np.abs((rot_t[i].inv() * Rot.from_matrix(data.xmat[b].reshape(3, 3))).as_rotvec()).max()) for i, b in enumerate(FB)))
    return x, rmax


def build_table(model, joints43, pelvis_xyz, pelvis_rpy, target_xyz, target_rpy, duration, wrist_body, part_kg,
                n_rows=41, exact_rows=(0, 5, 10, 15, 20, 25, 30, 35, 40), data=None):
    """Take-over table from sensor-level inputs: measured joints (43), estimated pelvis pose (xyz, planner rpy), target pose and
    the ramp duration (s over n_rows-1 intervals). Feet are held at the positions the measured joints give at the estimated pelvis
    pose. Legs: exact at every row (warm-started IK). Gains Kp, M, V and feedforward u0: designed at exact_rows only and
    interpolated in row index (the basis-free products). Returns a dict with the table-file keys.

    Contract for the runner (coordinator decision):
    - Build in the background while the hold law is active (about 1.7 s with the default nine design rows).
    - build_table raises RuntimeError when the target is unreachable with the feet planted (leg IK residual above 1e-6 at any row).
      For example, from the s7 arrival pose the pelvis can rise only about 2 to 3 mm. On refusal the runner keeps holding with the
      law in use, states the reason, and does not move the arm towards the rack.
    - exact_rows must include row 0 and the last row (no extrapolation); anything else raises ValueError.
    - Feet are held at the positions the measured joints give at the estimated pelvis pose."""
    if data is None:
        data = mj.MjData(model)
    qadr = np.array([model.joint(n).qposadr[0] for n in LQ.LEG_NAMES])
    dofadr = np.array([model.joint(n).dofadr[0] for n in LQ.LEG_NAMES])
    lo = np.array([model.jnt_range[model.joint(n).id][0] for n in LQ.LEG_NAMES])
    hi = np.array([model.jnt_range[model.joint(n).id][1] for n in LQ.LEG_NAMES])
    ARMQ = [model.joint(n).qposadr[0] for n in LQ.ARM_NAMES]; WY = model.joint('waist_yaw_joint').qposadr[0]
    j43 = np.asarray(joints43, float)
    q0 = np.array(model.qpos0, float)
    q0[0:3] = pelvis_xyz; q0[3:7] = _quat_wxyz(_prot(pelvis_rpy)); q0[7:50] = j43
    data.qpos[:] = q0; mj.mj_kinematics(model, data); mj.mj_comPos(model, data)
    pos_t = [data.xpos[model.body(b).id].copy() for b in LQ.FOOT_BODIES]
    rot_t = [Rot.from_matrix(data.xmat[model.body(b).id].reshape(3, 3)) for b in LQ.FOOT_BODIES]
    R0 = _prot(pelvis_rpy); p0 = np.asarray(pelvis_xyz, float)
    Rt = _prot(target_rpy); pt = np.asarray(target_xyz, float)
    legs = j43[qadr - 7].copy()
    arm_carry = j43[np.array(ARMQ) - 7].copy(); wy_carry = float(j43[WY - 7])
    if 0 not in exact_rows or (n_rows - 1) not in exact_rows:
        raise ValueError('exact_rows must include the first and the last row (no extrapolation)')
    pel = np.zeros((n_rows, 6)); legs_all = np.zeros((n_rows, 12))
    exact = {}
    for k in range(n_rows):
        u = k / (n_rows - 1); s = 3 * u ** 2 - 2 * u ** 3          # cubic smoothstep (planner reference)
        rel = (R0.inv() * Rt).as_rotvec()
        xyz = p0 + s * (pt - p0); Rs = R0 * Rot.from_rotvec(s * rel)
        pel[k] = np.r_[xyz, prpy(Rs)]
        qq = q0.copy(); qq[0:3] = xyz; e = Rs.as_quat(); qq[3:7] = [e[3], e[0], e[1], e[2]]
        legs, res = leg_ik_warm(model, data, qq, pos_t, rot_t, legs, qadr, dofadr, lo, hi)
        if not res < 1e-6:
            raise RuntimeError('take-over table: leg IK residual %.2e at row %d (target not reachable at the assumed feet)' % (res, k))
        legs_all[k] = legs
        if k in exact_rows:
            qq[qadr] = legs; qq[ARMQ] = arm_carry; qq[WY] = wy_carry
            D = LQ.Design(model, qq)
            try:
                u0, _, split = LQ.feedforward_split(D, part_kg=part_kg, wrist_body=wrist_body)
            except ValueError as e:
                raise RuntimeError('take-over table: row %d has no per-foot split inside the soles (10 mm) and the limits: %s' % (k, e))
            _, _, K = D.lqr(qz=[LQ.QZ_PEL, LQ.QZ_PEL, 400.0, 400.0, 400.0, 400.0], qint=LQ.Q_INT, r=LQ.R_CTRL)
            Nn = D.N; S = np.linalg.inv(Nn[0:6, :])
            exact[k] = dict(u0=u0, cop=split['cop_mm'], fm=split['foot_margin'], Kp=np.hstack([K[:, 0:6] @ S, K[:, 6:12] @ S, K[:, 12:14]]),
                            M=np.linalg.pinv(D.Bf) @ Nn.T,
                            V=Nn[0:6, :] @ np.linalg.pinv(np.vstack([Nn[6:18, :], Nn[3:6, :]])))
    ks = sorted(exact)

    def interp_rows(key):
        arr = np.array([exact[k][key] for k in ks]); out = []
        for k in range(n_rows):
            if k in exact:
                out.append(exact[k][key]); continue
            j = min(max(int(np.searchsorted(ks, k)) - 1, 0), len(ks) - 2)
            w = (k - ks[j]) / (ks[j + 1] - ks[j]); out.append((1 - w) * arr[j] + w * arr[j + 1])
        return np.array(out)

    cop_all = interp_rows('cop')                                  # (n_rows, 2 feet, 2) mm, pressure offset from each ankle
    fm_rows = np.array([exact[k]['fm'] for k in ks])              # margin ratios at the exact rows (1.0 = at the sole edge)
    return dict(t=np.linspace(0.0, duration, n_rows), pel=pel, legs=legs_all, u0=interp_rows('u0'), Kp=interp_rows('Kp'),
                M=interp_rows('M'), V=interp_rows('V'), arm_carry=arm_carry, wy_carry=np.array(wy_carry), q0=q0,
                foot_cop_mm=cop_all, foot_margin_exact=fm_rows, exact_rows_used=np.array(ks))


class BuildHandle:
    """A table build running in a child process (fork), so that the control loop in the parent is never blocked by the build
    (a thread would share the GIL with the control loop). ready() polls; result() returns the table dict or raises the child's
    error (RuntimeError for an unreachable target, as build_table)."""

    def __init__(self, conn, proc):
        self._conn = conn
        self._proc = proc
        self._value = None
        self._error = None
        self._got = False

    def ready(self):
        if not self._got and self._conn.poll():
            self._got = True
            try:
                kind, payload = self._conn.recv()
            except EOFError:                                  # child died (e.g. killed) before sending
                kind, payload = 'err', 'build process ended without a result'
            if kind == 'ok':
                self._value = payload
            else:
                self._error = payload
        return self._got

    def kill(self):
        """Stops this handle's own child process (a refused or late build must not stay blocked on its pipe)."""
        if self._proc.is_alive():
            self._proc.terminate()
        self._proc.join(1.0)

    def result(self, timeout=None):
        if not self._got:
            if timeout is None or self._conn.poll(timeout):
                self.ready()
        if not self._got:
            raise TimeoutError('table build not finished')
        self._proc.join()
        if self._error is not None:
            raise RuntimeError(self._error)
        return self._value


def start_build(model, joints43, pelvis_xyz, pelvis_rpy, target_xyz, target_rpy, duration, wrist_body, part_kg, **kw):
    """Starts build_table in a forked child process and returns a BuildHandle at once."""
    import multiprocessing as mp
    ctx = mp.get_context('fork')
    parent, child = ctx.Pipe(duplex=False)

    def _run():
        try:
            out = build_table(model, joints43, pelvis_xyz, pelvis_rpy, target_xyz, target_rpy, duration, wrist_body, part_kg, **kw)
            child.send(('ok', out))
        except Exception as e:
            child.send(('err', '%s: %s' % (type(e).__name__, e)))
        finally:
            child.close()

    proc = ctx.Process(target=_run, daemon=True)
    proc.start()
    child.close()
    return BuildHandle(parent, proc)


# ---- live move: the take-over table built during the run from the robot's own sensors (encoders, IMU, target_rel) ----

LIVE_MAX_XY_M = 0.080       # refuse a move larger than 80 mm in the plane
LIVE_MAX_UP_M = 0.002       # refuse if the pelvis would rise by more than 2 mm
LIVE_MAX_ATT_DEG = 15.0     # refuse an attitude change above 15 deg
LIVE_MAX_MOVED_M = 0.002    # refuse if the robot moved more than 2 mm since the snapshot
LIVE_MAX_SNAP_ATT_DEG = 0.2 # refuse if the attitude changed more than 0.2 deg since the snapshot
LIVE_MAX_DOWN_M = 0.080     # refuse a drop of more than 80 mm (the same bound as the plane move)
LIVE_MIN_MARGIN = 1.25      # CoP margin limit, every row
LIVE_MAX_BUILD_S = 8.0      # build deadline


class LiveMoveRefused(RuntimeError):
    """Refusal with a reason. The runner keeps holding with the law in use and states the reason (contract, build_table)."""


class LiveMove:
    def __init__(self, handle, t_start, info):
        self.handle = handle
        self.t_start = t_start
        self.info = info


def _ankle_positions(model, joints43):
    qadr = np.array([model.joint(n).qposadr[0] for n in LQ.LEG_NAMES])
    return LQ.ankle_rel(model, qadr, np.asarray(joints43, float)[qadr - 7]), qadr


def pelvis_moved_since(model, snapshot, joints43, imu_quat):
    """Displacement (m) of the robot since a snapshot {'joints': ..., 'imu': ...}, from the planted ankles and the IMU (the law's
    own estimator). Returns (position_m, attitude_deg)."""
    ank_s, _ = _ankle_positions(model, snapshot['joints'])
    r_now, qadr = _ankle_positions(model, joints43)
    R_s = Rot.from_quat([snapshot['imu'][1], snapshot['imu'][2], snapshot['imu'][3], snapshot['imu'][0]])
    R_n = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])
    pos, att = LQ.pelvis_estimate(ank_s, R_s, R_n, r_now)
    return float(np.linalg.norm(pos)), float(np.degrees(np.linalg.norm(att)))


def live_move(model, joints43, imu_quat, target_rel, part_kg, wrist_id, snapshot=None, duration=4.0):
    """Starts the table build for a move of the pelvis relative to its present pose, from the robot's own sensors only.
    target_rel = (dx, dy, dz, droll, dpitch, dyaw): dx, dy in the present heading frame (yaw of the IMU), dz world (up positive),
    attitude increments applied to the present attitude in the body frame (planner zyx convention). Pelvis start height from the
    planted ankles (no engine state, no file). Refuses with LiveMoveRefused before the build if the move is too large, the pelvis
    would rise more than 2 mm, the attitude change is above 15 deg, or the robot moved more than 2 mm since the snapshot.
    Returns a LiveMove; finish_live_move waits for the table (deadline 8 s) and checks the CoP margin of every row."""
    import time
    dx, dy, dz, droll, dpitch, dyaw = [float(v) for v in target_rel]
    if not np.all(np.isfinite([dx, dy, dz, droll, dpitch, dyaw])) or not np.all(np.isfinite(imu_quat)):
        raise LiveMoveRefused('non-finite target_rel or IMU quaternion')
    if not np.linalg.norm(np.asarray(imu_quat, float)) >= 1e-9:          # zero quaternion, as TableLaw.step
        raise LiveMoveRefused('zero IMU quaternion')
    if np.hypot(dx, dy) > LIVE_MAX_XY_M:
        raise LiveMoveRefused('move %.1f mm in the plane is above 80 mm' % (1e3 * np.hypot(dx, dy)))
    if dz > LIVE_MAX_UP_M:
        raise LiveMoveRefused('pelvis would rise %.1f mm (limit 2 mm)' % (1e3 * dz))
    if -dz > LIVE_MAX_DOWN_M:
        raise LiveMoveRefused('pelvis would drop %.1f mm (limit 80 mm)' % (-1e3 * dz))
    dR = Rot.from_euler('zyx', [dyaw, dpitch, droll])
    if np.degrees(dR.magnitude()) > LIVE_MAX_ATT_DEG:
        raise LiveMoveRefused('attitude change %.1f deg is above 15 deg' % np.degrees(dR.magnitude()))
    if snapshot is not None:
        moved, att = pelvis_moved_since(model, snapshot, joints43, imu_quat)
        if moved > LIVE_MAX_MOVED_M:
            raise LiveMoveRefused('robot moved %.1f mm since the snapshot (limit 2 mm)' % (1e3 * moved))
        if att > LIVE_MAX_SNAP_ATT_DEG:
            raise LiveMoveRefused('attitude changed %.2f deg since the snapshot (limit 0.2 deg)' % att)
    R_now = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])
    yaw = float(R_now.as_euler('zyx')[0])
    ank, _ = _ankle_positions(model, joints43)
    z0 = -float(np.mean(ank[:, 2]))                       # pelvis height above the floor from the planted ankles
    rpy_now = prpy(R_now)
    p0 = np.array([0.0, 0.0, z0])
    d_world = Rot.from_euler('z', yaw).apply(np.array([dx, dy, 0.0]))
    p_t = p0 + np.array([d_world[0], d_world[1], dz])
    R_t = R_now * dR
    rpy_t = prpy(R_t)
    t_start = time.perf_counter()
    handle = start_build(model, joints43, p0, rpy_now, p_t, rpy_t, duration, wrist_id, part_kg)
    info = dict(xy_mm=1e3 * float(np.hypot(dx, dy)), dz_mm=1e3 * dz, att_deg=float(np.degrees(dR.magnitude())), yaw0=yaw,
                pelvis_start=p0, target=p_t, rpy_target=rpy_t)
    return LiveMove(handle, t_start, info)


def _row_margins(model, table, wrist_id, part_kg):
    """CoP margin (exact CoM with the part over the support hull) at every row of a table."""
    qadr = np.array([model.joint(n).qposadr[0] for n in LQ.LEG_NAMES])
    ARMQ = [model.joint(n).qposadr[0] for n in LQ.ARM_NAMES]; WY = model.joint('waist_yaw_joint').qposadr[0]
    q0 = np.asarray(table['q0'], float)
    d = mj.MjData(model)
    out = []
    for k in range(len(table['t'])):
        qq = q0.copy(); qq[0:3] = np.asarray(table['pel'])[k, :3]
        e = _prot(np.asarray(table['pel'])[k, 3:6]).as_quat(); qq[3:7] = [e[3], e[0], e[1], e[2]]
        qq[qadr] = np.asarray(table['legs'])[k]; qq[ARMQ] = np.asarray(table['arm_carry']); qq[WY] = float(table['wy_carry'])
        d.qpos[:50] = qq[:50]; mj.mj_kinematics(model, d); mj.mj_comPos(model, d)
        pb = model.body('pelvis').id; mt = model.body_subtreemass[pb]
        com = d.subtree_com[pb].copy(); com = (com * mt + part_kg * d.xpos[wrist_id]) / (mt + part_kg)
        hp = LQ.hull_halfplanes(LQ.contact_points_xy(model, d, LQ.FOOT_BODIES))
        out.append(LQ.margin_fraction(com[:2], hp))
    return np.array(out)


def finish_live_move(model, live, part_kg, wrist_id):
    """Waits for the table (deadline LIVE_MAX_BUILD_S from the start of the build), refuses if the build failed or the CoP margin
    is below 1.25 in any row. Returns the table dict. Raises LiveMoveRefused with the reason otherwise."""
    import time
    left = LIVE_MAX_BUILD_S - (time.perf_counter() - live.t_start)
    if not live.handle.ready() and (left <= 0 or not _wait(live.handle, left)):
        live.handle.kill()
        raise LiveMoveRefused('build longer than 8 s')
    try:
        table = live.handle.result(timeout=0)
    except RuntimeError as e:
        live.handle.kill()
        raise LiveMoveRefused('build refused: %s' % e)
    margins = _row_margins(model, table, wrist_id, part_kg)
    if not float(margins.min()) >= LIVE_MIN_MARGIN:          # NaN margins refuse too
        raise LiveMoveRefused('CoP margin %.2f below 1.25 at row %d' % (margins.min(), int(np.argmin(margins))))
    table['margins'] = margins
    return table


def _wait(handle, seconds):
    import time
    t_end = time.perf_counter() + seconds
    while time.perf_counter() < t_end:
        if handle.ready():
            return True
        time.sleep(0.005)
    return handle.ready()
