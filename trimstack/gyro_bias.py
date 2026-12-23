"""Gyro bias from the stance leg chain (policy side). Default off: Mission applies it only when TRIM_GYRO_BIAS=legchain.

Method. With a stance foot fixed on the floor, the pelvis rotation between two times follows from the leg joints alone:
R_kin = Rc0 Rc1^T, where Rc is the stance foot orientation in the pelvis frame at the window ends. The gyro rotation over the
same window is R_gyro = prod exp(w dt). With no bias the two agree; the bias is rotvec(R_kin^T R_gyro) / T.
Encoder positions enter as 50-sample means at each end of the window, so position noise is averaged; constant encoder
offsets cancel to first order.

Gates, all from the robot's own signals (encoders and gyro), per window of 2 s (1 kHz samples). Two gates:
- joint slope: the least-squares slope of each of the 12 leg joints must be at most SLOPE_MAX (0.01 deg/s). A moving leg
  is refused. This is the additional gate approved on top of the two limits below.
- left against right: the two stance chains must give biases that agree within LR_MAX (0.02 deg/s) on each axis. A rocking
  sole that rotates on its own gives a difference and is refused.
- standard error: the spread of the gyro samples over the window, divided by sqrt(N). Not gated here: the rule in decide()
  uses it per window (SE_MAX: a window passing it is used alone, a single-window route), and the filter uses it as the
  window's noise when no window passes.
A window that passes the three gates gives the bias. decide() picks the bias in use (single window or filter, see decide);
it is frozen when the walk starts. Without a valid window the module reports 'no bias' by name and nothing is subtracted (no silent zero).

Known gap (stated, not gated): a common-mode sole rotation of both soles, with the joints still, is not seen. Both chains then
agree, the left-right check passes, and the bias error equals the sole rotation: 0.03 deg/s gives about 0.035 deg/s, i.e.
about 0.56 deg over 16 s of walking. The method is therefore accepted for standing only, before the walk.
"""
import copy
import dataclasses

import mujoco as mj
import numpy as np

WINDOW_S = 2.0
DT = 0.001
N = int(round(WINDOW_S / DT))
AVG = 50
SLOPE_MAX = np.radians(0.01)     # joint slope, rad/s (0.01 deg/s)
LR_MAX = np.radians(0.02)        # left against right chain bias, rad/s
SE_MAX = np.radians(0.01)        # per-window standard error: a window within it is used alone (decide, single route)
# Filter (filter_limits.txt, fixed before the run)
SYS_RAD = SLOPE_MAX * np.sqrt(6.0)     # systematic per window: one chain's six joints at the slope gate, common mode (no averaging)
WALK_RAD = np.radians(1e-6)            # bias random walk, rad/s per sqrt(s): the profile's walk value (ASSUMED in the noise profile)
INNOV_MAX = 10.828                     # chi-square 1 dof at 99.9 %: normalised innovation limit
T_DESIGN_S = 18.0                      # planned walk time after the stop (design value)
HEAD_DEMAND_RAD = np.radians(0.5)      # heading error demand at the stop, 2 sigma
SIGMA_GATE = HEAD_DEMAND_RAD / (2.0 * T_DESIGN_S)   # 0.0139 deg/s
LEG_NAMES = ['left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint', 'left_knee_joint',
             'left_ankle_pitch_joint', 'left_ankle_roll_joint', 'right_hip_pitch_joint', 'right_hip_roll_joint',
             'right_hip_yaw_joint', 'right_knee_joint', 'right_ankle_pitch_joint', 'right_ankle_roll_joint']
FOOT_BODY = {'L': 'left_ankle_roll_link', 'R': 'right_ankle_roll_link'}
MODES = ('', 'legchain')


def mode_from_env(value):
    """TRIM_GYRO_BIAS: unset or empty is off; 'legchain' is on; any other value is refused (no silent off)."""
    if value is None or value == '':
        return ''
    if value not in MODES:
        raise ValueError('TRIM_GYRO_BIAS must be unset or legchain (got %r)' % (value,))
    return value


class LegChainBias:
    """Feed one sample per control tick with push(joints, gyro); estimate() returns the result for the latest 2 s window."""

    def __init__(self, model):
        self.m = model
        self.d = mj.MjData(model)
        self.qadr = [int(model.joint(n).qposadr[0]) for n in LEG_NAMES]
        self.foot = {s: model.body(b).id for s, b in FOOT_BODY.items()}
        self.jbuf = np.zeros((N, 12)); self.gbuf = np.zeros((N, 3))
        self.count = 0
        self._t = (np.arange(N) * DT) - (N - 1) * DT / 2.0
        self._A = np.vstack([np.ones(N), self._t]).T

    def push(self, joints, gyro):
        i = self.count % N
        self.jbuf[i] = np.asarray(joints, float)[:12]
        self.gbuf[i] = np.asarray(gyro, float)
        self.count += 1

    def _window(self):
        """the latest N samples in time order"""
        i = self.count % N
        return np.roll(self.jbuf, -i, axis=0), np.roll(self.gbuf, -i, axis=0)

    def _foot_quat(self, q12, side):
        d = self.d
        d.qpos[:] = 0.0; d.qpos[3] = 1.0          # pelvis at identity: foot orientation in the pelvis frame
        for a, v in zip(self.qadr, q12):
            d.qpos[a] = v
        mj.mj_kinematics(self.m, d)
        q = np.zeros(4)
        mj.mju_mat2Quat(q, np.ascontiguousarray(d.xmat[self.foot[side]]).ravel())
        return q

    def _chain_bias(self, j0, j1, qg, side):
        q0 = self._foot_quat(j0, side); q1 = self._foot_quat(j1, side)
        q1c = np.zeros(4); mj.mju_negQuat(q1c, q1)
        rk = np.zeros(4); mj.mju_mulQuat(rk, q0, q1c)          # Rc0 Rc1^T
        rkc = np.zeros(4); mj.mju_negQuat(rkc, rk)
        e = np.zeros(4); mj.mju_mulQuat(e, rkc, qg)            # R_kin^T R_gyro
        v = np.zeros(3); mj.mju_quat2Vel(v, e, 1.0)            # rotation vector over the window
        return v / (N * DT)

    def estimate(self):
        """dict(ok, reason, bias, lr, se, slope): ok False gives the reason by name; bias is the mean of the two chains."""
        if self.count < N:
            return dict(ok=False, reason='window not full', bias=None)
        J, G = self._window()
        slope = np.abs(np.linalg.lstsq(self._A, J, rcond=None)[0][1]).max()
        if slope > SLOPE_MAX:
            return dict(ok=False, reason='leg joints moving (slope %.4f deg/s)' % np.degrees(slope), bias=None, slope=slope)
        j0 = J[:AVG].mean(axis=0); j1 = J[-AVG:].mean(axis=0)
        qg = np.array([1.0, 0.0, 0.0, 0.0])
        for w in G:
            mj.mju_quatIntegrate(qg, w, DT)
        bl = self._chain_bias(j0, j1, qg, 'L'); br = self._chain_bias(j0, j1, qg, 'R')
        lr = np.abs(bl - br)
        se = G.std(axis=0, ddof=1) / np.sqrt(N)
        out = dict(bias=0.5 * (bl + br), lr=lr, se=se, slope=slope)
        if np.any(lr > LR_MAX):
            return dict(out, ok=False, reason='left and right chains differ (%.4f deg/s)' % np.degrees(lr.max()))
        return dict(out, ok=True, reason='')


class BiasFilter:
    """Scalar Kalman filter per axis, state = gyro bias (filter_limits.txt F4-F9). Accepted (non-overlapping) windows
    are fed in time order. Variance per window R = SE^2 + SYS^2; process noise WALK^2 per second between windows. A window
    whose normalised innovation exceeds INNOV_MAX on any axis is dropped by name (state unchanged)."""

    def __init__(self):
        self.x = None; self.P = None; self.t_last = None; self.t_newest = None; self.n = 0
        self.last_end = None

    def update(self, t_end, result):
        """Returns (accepted, reason). The first call sets the state; later calls are tested against it."""
        if not result.get('ok'):
            return False, 'window refused'
        if self.last_end is not None and abs(t_end - self.last_end) < WINDOW_S - 1e-9:
            return False, 'overlaps the previous window'
        z = np.asarray(result['bias'], float)
        R = np.asarray(result['se'], float) ** 2 + SYS_RAD ** 2
        if self.n == 0:
            self.x = z.copy(); self.P = R.copy()
        else:
            P = self.P + WALK_RAD ** 2 * abs(t_end - self.t_last)
            nu = z - self.x
            chi = nu ** 2 / (P + R)
            if np.any(chi > INNOV_MAX):
                ax = int(np.argmax(chi))
                return False, 'inconsistent window (normalised innovation %.1f on axis %d)' % (chi[ax], ax)
            K = P / (P + R)
            self.x = self.x + K * nu
            self.P = (1.0 - K) * P
        self.t_last = float(t_end); self.last_end = float(t_end); self.n += 1
        self.t_newest = float(t_end) if self.t_newest is None else max(self.t_newest, float(t_end))
        return True, ''

    def sigma(self):
        return None if self.P is None else np.sqrt(self.P)

    def state(self):
        """dict(status, bias, sigma, expected_heading_err_deg): status 'usable' (sigma within the gate on every axis),
        'reduced accuracy' (corrected, above the gate: docking decides), or 'no window' (raw gyro, not corrected)."""
        if self.n == 0:
            return dict(status='no window', bias=None, sigma=None, expected_heading_err_deg=None, t_newest=None)
        sg = self.sigma()
        status = 'usable' if float(sg.max()) <= SIGMA_GATE + 1e-15 else 'reduced accuracy'
        return dict(status=status, bias=self.x.copy(), sigma=sg,
                    expected_heading_err_deg=float(np.degrees(2.0 * sg.max() * T_DESIGN_S)), t_newest=self.t_newest)


def select_backward(wins, n=None):
    """wins: list of (t_end, bias, se) in time order. Keeps the newest window and then the newest earlier windows that end
    at least WINDOW_S before the one kept (non-overlapping). n: at most this many (the newest ones). Returns time order."""
    sel = []
    for w in reversed(wins):
        if not sel or sel[-1][0] - w[0] >= WINDOW_S - 1e-9:
            sel.append(w)
            if n is not None and len(sel) == n:
                break
    return list(reversed(sel))


def filter_state(wins, n=None):
    """The filter over the backward selection, processed NEWEST FIRST so the state is anchored on the newest window
    (filter_limits.txt A1). Returns (state dict, used window times, dropped reasons)."""
    f = BiasFilter(); dropped = []; used = []
    for t, b, se in reversed(select_backward(wins, n)):
        ok, why = f.update(t, dict(ok=True, bias=b, se=se))
        if ok:
            used.append(float(t))
        else:
            dropped.append('t=%.3f s: %s' % (t, why))
    return f.state(), sorted(used), dropped


def decide(wins):
    """The rule in the policy (coordinator decision, 2026-12-23). wins: (t_end, bias, se) in time order.
    1. Single window: the newest window whose own standard error is within SE_MAX is used, as in the committed b841815e8 rule.
    2. Only if NO window passes its own limit: the filter over the non-overlapping windows (filter_state), status as the
       filter gives it ('usable' or 'reduced accuracy'), with the expected heading error.
    Returns dict(route, bias, status, sigma, expected_heading_err_deg, t_newest, used, dropped); route 'none' when no window."""
    for t, b, se in reversed(wins):
        if np.all(se <= SE_MAX):
            return dict(route='single', bias=np.asarray(b, float), status='single window (passes its noise limit)',
                        sigma=np.asarray(se, float), expected_heading_err_deg=None, t_newest=float(t),
                        used=[float(t)], dropped=[])
    st, used, dropped = filter_state(wins)
    if st['bias'] is None:
        return dict(route='none', bias=None, status='no window', sigma=None, expected_heading_err_deg=None,
                    t_newest=None, used=[], dropped=dropped)
    return dict(route='filter', bias=st['bias'], status=st['status'], sigma=st['sigma'],
                expected_heading_err_deg=st['expected_heading_err_deg'], t_newest=st['t_newest'], used=used, dropped=dropped)


def corrected_obs(obs, bias):
    """The observation with the gyro bias removed. bias None: the same object, unchanged. The policy sample is a frozen
    dataclass, so a corrected copy is made with dataclasses.replace; other objects are shallow-copied."""
    if bias is None:
        return obs
    g = np.asarray(obs.gyro, float) - bias
    if dataclasses.is_dataclass(obs):
        return dataclasses.replace(obs, gyro=g)
    new = copy.copy(obs)
    new.gyro = g
    return new
