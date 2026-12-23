"""Part-loss monitor for the carry: finger excursion past the grip plus grip-effort collapse, for N ms.

Policy-side inputs only: the right-hand encoder positions (7 joints, NaN allowed), and the right-hand joint torque
commands the policy itself sent (7 joints). No part pose, contact, tactile or simulator field is read. Stateless apart
from the PartMonitor object the caller holds; time is the caller's tick clock (seconds).

Rule (frozen before the held-out seeds were read, see validation/insert_tail_study/LOSS_NOTES.md):
  reference (once, at the carry start, median over REF_S seconds):
      q_ref[j]   encoder position of each right-hand joint
      tau_ref[j] commanded torque of each right-hand joint
      grip[j]    |tau_ref[j]| >= GRIP_NM (joints that were pushing on the part)
      s[j]       sign(tau_ref[j]), the closing direction of the grip
  per tick:
      x = max over grip joints of s[j]*(q[j] - q_ref[j])     (rad; > 0 is closed past the grip position)
      f = sum_j |tau[j]| / sum_j |tau_ref[j]|                (all seven joints; ~1 while the grip holds)
      condition = (x > X_THR) and (f < F_THR)
  alarm when the condition has held for at least N_MS consecutive milliseconds of valid samples.

A NaN in any of the 14 inputs is "invalid": no alarm, the hold timer restarts, the status says so.
Once an alarm is raised it latches until reset(). The caller zeroes the walk command, holds, and records the reason.

Flag: the monitor is inert unless TRIM_PART_MONITOR=1 (default off). When off, update() returns status 'off'.
"""
import math
import os

import numpy as np

# Right-hand joints in the order used here: thumb0, thumb1, thumb2, middle0, middle1, index0, index1.
# Encoder bus columns follow the model's joint (qpos) order; torque bus columns follow the actuator order.
ENCODER_COLS = (36, 37, 38, 39, 40, 41, 42)
TORQUE_COLS = (36, 37, 38, 41, 42, 39, 40)

REF_S = 1.0          # reference window after the carry start (s)
GRIP_NM = 0.05       # a joint counts as gripping if its reference torque magnitude is at least this (N m)
MIN_REF_NM = 0.05    # the sum of reference torques must reach this, else there is no grip to watch
X_THR = 0.020        # rad, closed past the grip position
F_THR = 0.30         # fraction of the reference grip effort that is still commanded
N_MS = 100           # consecutive valid milliseconds the condition must hold

ENV_FLAG = 'TRIM_PART_MONITOR'


def enabled():
    """Default off. Set TRIM_PART_MONITOR=1 to let the monitor act."""
    return os.environ.get(ENV_FLAG, '0') == '1'


def _finite(a):
    return bool(np.all(np.isfinite(a)))


def reference(q_win, tau_win):
    """Reference from a window of samples: q_win and tau_win are (N, 7) arrays. Returns a dict, or None when the
    window has no usable samples or no joint is gripping (the monitor then never arms)."""
    q_win = np.asarray(q_win, float)
    tau_win = np.asarray(tau_win, float)
    ok = np.all(np.isfinite(q_win), axis=1) & np.all(np.isfinite(tau_win), axis=1)
    if not ok.any():
        return None
    q_ref = np.median(q_win[ok], axis=0)
    tau_ref = np.median(tau_win[ok], axis=0)
    if np.abs(tau_ref).sum() < MIN_REF_NM:
        return None
    grip = np.abs(tau_ref) >= GRIP_NM
    if not grip.any():
        return None
    return dict(q_ref=q_ref, tau_ref=tau_ref, grip=grip, s=np.where(tau_ref >= 0., 1., -1.),
                tau_sum=float(np.abs(tau_ref).sum()))


class PartMonitor:
    """Holds the reference and the hold timer. update() takes one tick of policy-side inputs."""

    def __init__(self, ref, n_ms=N_MS, x_thr=X_THR, f_thr=F_THR, tick_s=0.001):
        self.ref = ref
        self.n_ticks = int(round(n_ms * 0.001 / tick_s))
        self.x_thr = x_thr
        self.f_thr = f_thr
        self.run = 0
        self.alarm = None          # dict(t=..., reason=...) once raised
        self.invalid_ticks = 0
        self.last_x = None
        self.last_f = None

    def update(self, t, q, tau):
        """q: 7 encoder positions (rad); tau: 7 commanded torques (N m), both in the right-hand order above.
        Returns one of 'off', 'unarmed', 'invalid', 'ok', 'alarm'."""
        if not enabled():
            return 'off'
        if self.alarm is not None:
            return 'alarm'
        if self.ref is None:
            return 'unarmed'
        q = np.asarray(q, float).reshape(-1)
        tau = np.asarray(tau, float).reshape(-1)
        if q.shape != (7,) or tau.shape != (7,) or not (_finite(q) and _finite(tau)) or not math.isfinite(float(t)):
            self.run = 0
            self.invalid_ticks += 1
            return 'invalid'
        r = self.ref
        x = float(np.max(np.where(r['grip'], r['s'] * (q - r['q_ref']), -np.inf)))
        f = float(np.abs(tau).sum() / r['tau_sum'])
        self.last_x, self.last_f = x, f
        if x > self.x_thr and f < self.f_thr:
            self.run += 1
            if self.run >= self.n_ticks:
                self.alarm = dict(t=float(t), reason='grip effort collapsed while fingers closed past the grip position',
                                  x_rad=round(x, 4), f=round(f, 3))
                return 'alarm'
        else:
            self.run = 0
        return 'ok'

    def reset(self):
        self.run = 0
        self.alarm = None
        self.invalid_ticks = 0


def from_window(q_win, tau_win, **kw):
    """Convenience: build a monitor from the reference window. Returns None when there is no grip to watch."""
    ref = reference(q_win, tau_win)
    return None if ref is None else PartMonitor(ref, **kw)


def bus_inputs(sensors_row, ctrl_row):
    """Split one bus row into the monitor's inputs: (q, tau) for the right hand. Both rows are policy-side."""
    s = np.asarray(sensors_row, float)
    c = np.asarray(ctrl_row, float)
    return s[list(ENCODER_COLS)], c[list(TORQUE_COLS)]
