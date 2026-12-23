"""ContactGuard: external force at the right wrist from the arm and waist residual, and the reaction state machine.

Signal (inputs: measured joint angles and rates, the robot's own commanded arm/waist targets and their rates, the model):
    r = M(q) qacc - pd - passive(q, qd),   pd = kp (tq - q) + kd (tv - qd)          (8 rows: arm + waist yaw)
    F = least squares of J^T F = r on the wrist-point Jacobian (3 axes).
Preconditions: the law adds the bias (gravity, Coriolis) and the held-part compensation, so the held part needs no term.
qacc and tv must be causal differences of the measured/commanded values (the caller provides them). The base acceleration
enters through M; zeroing it changes F by under 0.01 N on the recordings checked. Joint friction is not in the model.

Thresholds (noise-free simulation only; a robot noise level is not measured yet): contact-free peak norm about 1.0 N on
the recordings (1.4 N pre-contact peak in case 7-21 with centred differences; recheck with causal ones). ALARM_N = 2.0 N.
"""
import copy

import numpy as np
import mujoco as mj

from . import insert_route as IR

WRIST_BODY = 'right_wrist_yaw_link'
GUARD_JOINTS = tuple(IR.ARM_JOINTS) + (IR.WAIST_YAW,)     # the 8 joints of the recordings (arm_cols)
ALARM_N = 2.0                   # norm of the force deviation that raises the alarm (N)
PERSIST = 2                     # consecutive samples above ALARM_N (sample rate of the caller)
BASE_S = 0.2                    # baseline window after activation (s)
BASE_MIN = 10                   # minimum baseline samples; the baseline is not set before this
ZERO_MAX_N = 2.0               # norm limit (N) of any baseline or zero sample, raw (before the zero): above it a contact is assumed (alarm)
STOP_LIMIT_S = 0.05             # the path must be stopped within this time of the alarm (s)
HOLD_LIMIT_S = 0.2              # the force must stay above the limit this long to back off (s)
BACK_MM = 30.0                  # back-off along the path (mm)
BACK_SPEED_SCALE = 0.5          # back-off speed relative to the path speed
MAX_RETRIES = 2                 # planner retries after a contact (the third contact is a failure)
REG_LAMBDA = 0.05               # Tikhonov weight of the force solve (N-scale): limits noise amplification in weak directions


def gain(name):
    """Bench law gains (trimstack bench law): waist 600/25, shoulder and elbow 255/9, wrist 120/2.5. Bench values only."""
    if 'waist' in name:
        return 600.0, 25.0
    if 'shoulder' in name or 'elbow' in name:
        return 255.0, 9.0
    return 120.0, 2.5


class ContactGuard:
    def __init__(self, model, kp, kd, joints=GUARD_JOINTS, alarm_N=ALARM_N, persist=PERSIST, base_s=BASE_S):
        """kp, kd: the arm and waist gains of the law (one per joint, in joints order). Required."""
        self.m = copy.deepcopy(model)
        self.m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT     # the scene contacts are not needed for this signal
        self.d = mj.MjData(self.m)
        self.jid = [self.m.joint(n).id for n in joints]
        self.dof = np.array([self.m.jnt_dofadr[j] for j in self.jid])
        self.qadr = np.array([self.m.jnt_qposadr[j] for j in self.jid])
        self.kp = np.asarray(kp, float)
        self.kd = np.asarray(kd, float)
        if self.kp.shape != (len(joints),) or self.kd.shape != (len(joints),):
            raise ValueError('kp and kd need one value per guard joint')
        self.wrist = self.m.body(WRIST_BODY).id
        self.alarm_N = float(alarm_N)
        self.persist = int(persist)
        self.base_s = float(base_s)
        self.M = np.zeros((self.m.nv, self.m.nv))
        self.active = False
        self.t_on = None
        self.base = None
        self.base_acc = []
        self.count = 0
        self.zero = np.zeros(len(joints))      # per-joint torque offset (Nm), from zero_finish()
        self.raw = np.zeros(3)                 # the last force without the zero (N), for the baseline and zero limits
        self.zero_buf = []
        self.zero_ok = True

    def _residual(self, qpos, qvel, qacc, tau_cmd):
        """Per-joint torque residual (Nm) and the wrist Jacobian (3 x guard joints). tau_cmd: the PD torque the law
        actually applies on the guard joints, kp*(tq+off-q)+kd*(tv-qd) (the full commanded torque, off included)."""
        qpos = np.asarray(qpos, float)
        qvel = np.asarray(qvel, float)
        qacc = np.asarray(qacc, float)
        tau_cmd = np.asarray(tau_cmd, float)
        if qpos.shape != (self.m.nq,) or qvel.shape != (self.m.nv,) or qacc.shape != (self.m.nv,):
            raise ValueError('contact guard: state shape mismatch')
        if tau_cmd.shape != self.kp.shape:
            raise ValueError('contact guard: torque shape mismatch')
        for x in (qpos, qvel, qacc, tau_cmd):
            if not np.all(np.isfinite(x)):
                raise ValueError('contact guard: non-finite input')
        m, d = self.m, self.d
        d.qpos[:] = qpos
        d.qvel[:] = qvel
        mj.mj_forward(m, d)
        mj.mj_fullM(m, d, self.M)
        jp = np.zeros((3, m.nv))
        mj.mj_jacBody(m, d, jp, None, self.wrist)
        r = (self.M @ qacc)[self.dof] - tau_cmd - d.qfrc_passive[self.dof]
        return r, jp[:, self.dof].T

    def force(self, qpos, qvel, qacc, tau_cmd):
        """Force at the wrist point (world, N), regularized least squares, after the per-joint zero."""
        r, A = self._residual(qpos, qvel, qacc, tau_cmd)
        self.raw = np.linalg.solve(A.T @ A + REG_LAMBDA ** 2 * np.eye(3), A.T @ r)     # the signal without the zero
        return np.linalg.solve(A.T @ A + REG_LAMBDA ** 2 * np.eye(3), A.T @ (r - self.zero))

    def zero_collect(self, qpos, qvel, qacc, tau_cmd):
        """Waiting point: one sample of the per-joint torque residual (arm still, no contact)."""
        r, A = self._residual(qpos, qvel, qacc, tau_cmd)
        F_raw = np.linalg.solve(A.T @ A + REG_LAMBDA ** 2 * np.eye(3), A.T @ r)     # the signal without any zero (no ratchet)
        if not np.linalg.norm(F_raw) < ZERO_MAX_N:
            self.zero_ok = False                     # a contact (or a large force) at the waiting point: no zero
        self.zero_buf.append(r)

    def zero_finish(self):
        """Per-joint zero = median of the collected residuals (joint space, so the constant torque errors of the law,
        offset included, are removed without a posture-dependent force term). Needs at least one sample."""
        if not self.zero_buf:
            raise ValueError('zero_finish: no samples')
        if not self.zero_ok:
            self.zero_buf = []
            self.zero_ok = True
            raise ValueError('zero_finish: raw residual force above %.1f N (norm) at the waiting point (contact)' % ZERO_MAX_N)
        self.zero = np.median(np.array(self.zero_buf), axis=0)
        self.zero_buf = []
        return self.zero

    def activate(self, t):
        """Start watching (100 mm before the rack, and again in the withdrawal). Raw alarm and baseline run from here."""
        if not np.isfinite(float(t)):
            raise ValueError('activate: time must be finite')
        self.active = True
        self.t_on = float(t)
        self.base = None
        self.base_acc = []
        self.count = 0

    def deactivate(self):
        self.active = False

    def step(self, t, qpos, qvel, qacc, tau_cmd):
        """One causal sample. Returns dict(F, dev, norm, alarm, reason). Before the baseline the alarm uses the raw force
        norm; after it, the deviation from the baseline. A non-finite signal or time alarms at once (fail safe)."""
        if not self.active:
            return dict(F=None, dev=None, norm=None, alarm=False, reason=None)
        if not np.isfinite(float(t)):
            return dict(F=None, dev=None, norm=None, alarm=True, reason='signal')
        try:
            F = self.force(qpos, qvel, qacc, tau_cmd)
        except ValueError:
            return dict(F=None, dev=None, norm=None, alarm=True, reason='signal')
        t = float(t)
        if self.base is None:
            # before the baseline: a jump away from the running median alarms (a constant offset is not a contact)
            ref = np.median(np.array(self.base_acc), axis=0) if len(self.base_acc) >= 4 else None
            n_jump = float(np.linalg.norm(F - ref)) if ref is not None else 0.0
            self.count = self.count + 1 if n_jump > self.alarm_N else 0
            if self.count >= self.persist:
                return dict(F=F, dev=F - ref, norm=n_jump, alarm=True, reason='force')   # jump samples are not kept
            if not np.linalg.norm(self.raw) < ZERO_MAX_N:
                return dict(F=F, dev=None, norm=float(np.linalg.norm(self.raw)), alarm=True, reason='baseline')   # contact at activation
            if n_jump <= self.alarm_N:
                self.base_acc.append(F)          # a sample that jumps is never part of the baseline
            if t - self.t_on >= self.base_s and len(self.base_acc) >= BASE_MIN:
                self.base = np.median(np.array(self.base_acc), axis=0)   # median: robust to the start transient
                self.count = 0
            return dict(F=F, dev=None, norm=n_jump, alarm=False, reason=None)
        dev = F - self.base
        n = float(np.linalg.norm(dev))
        self.count = self.count + 1 if n > self.alarm_N else 0
        alarm = self.count >= self.persist
        return dict(F=F, dev=dev, norm=n, alarm=alarm, reason='force' if alarm else None)


class ContactReaction:
    """Reaction to a contact. Commands: 'run' (path), 'hold' (stop, keep the arm), 'back' (back off along the path), 'none'.
    States: running, hold, back, contact (the planner may retry), retreat (failed; the caller retreats and reports FAILED).
    Call on_alarm once per rising edge of the guard alarm; call step every sample; back_done when the back-off has run."""

    def __init__(self):
        self.state = 'running'
        self.t_alarm = None
        self.contacts = 0
        self.clear_n = 0

    def on_alarm(self, t):
        if self.state != 'running':                       # the contact is already being handled: no new count
            return self._cmd()
        self.contacts += 1
        self.t_alarm = float(t)
        self.clear_n = 0
        if self.contacts > MAX_RETRIES:
            self.state = 'retreat'
            return dict(cmd='hold', status=self.state, failed=True, stop_by=float(t) + STOP_LIMIT_S)
        self.state = 'hold'
        return dict(cmd='hold', status=self.state, stop_by=float(t) + STOP_LIMIT_S, failed=False)

    def step(self, t, alarm_on):
        if self.state == 'hold':
            if not alarm_on:
                self.clear_n += 1
                if self.clear_n >= PERSIST:
                    self.state = 'contact'
                    return dict(cmd='hold', status='contact', retry=True)
                return dict(cmd='hold', status='hold')
            self.clear_n = 0
            if float(t) - self.t_alarm >= HOLD_LIMIT_S:
                self.state = 'back'
                return dict(cmd='back', status='back', back_mm=BACK_MM, speed_scale=BACK_SPEED_SCALE)
            return dict(cmd='hold', status='hold')
        return self._cmd()

    def back_done(self):
        if self.state == 'back':
            self.state = 'contact'
        return dict(status=self.state, retry=self.state == 'contact')

    def retry(self):
        """The planner retries with a new measurement (only in contact, with retries left)."""
        if self.state != 'contact':
            raise RuntimeError('retry is allowed only in state contact')
        self.state = 'running'
        return dict(status=self.state)

    def _cmd(self):
        if self.state == 'back':
            return dict(cmd='back', status='back', back_mm=BACK_MM, speed_scale=BACK_SPEED_SCALE)
        if self.state in ('hold', 'contact', 'retreat'):
            return dict(cmd='hold', status=self.state)
        return dict(cmd='none', status=self.state)
