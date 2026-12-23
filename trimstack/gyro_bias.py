"""Gyro bias from the stance leg chain (policy side). Default off: Mission applies it only when TRIM_GYRO_BIAS=legchain.

Method. With a stance foot fixed on the floor, the pelvis rotation between two times follows from the leg joints alone:
R_kin = Rc0 Rc1^T, where Rc is the stance foot orientation in the pelvis frame at the window ends. The gyro rotation over the
same window is R_gyro = prod exp(w dt). With no bias the two agree; the bias is rotvec(R_kin^T R_gyro) / T.
Encoder positions enter as 50-sample means at each end of the window, so position noise is averaged; constant encoder
offsets cancel to first order.

Gates, all from the robot's own signals (encoders and gyro), per window of 2 s (1 kHz samples). Three gates:
- joint slope: the least-squares slope of each of the 12 leg joints must be at most SLOPE_MAX (0.01 deg/s). A moving leg
  is refused. This is the additional gate approved on top of the two limits below.
- left against right: the two stance chains must give biases that agree within LR_MAX (0.02 deg/s) on each axis. A rocking
  sole that rotates on its own gives a difference and is refused.
- standard error: the spread of the gyro samples over the window, divided by sqrt(N), must be at most SE_MAX (0.01 deg/s).
A window that passes all gates gives the bias. The last valid window before the walk is used; the bias is frozen when the
walk starts. Without a valid window the module reports 'no bias' by name and nothing is subtracted (no silent zero).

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
SE_MAX = np.radians(0.01)        # standard error of the window mean, rad/s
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
        if np.any(se > SE_MAX):
            return dict(out, ok=False, reason='gyro standard error %.4f deg/s' % np.degrees(se.max()))
        return dict(out, ok=True, reason='')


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
