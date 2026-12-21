"""Proprioceptive support detector for the supported release (TRIM_PLACE_SUPPORTED_RELEASE, DEVELOPMENT).

Inputs are the arm motor torques (proprioception) and the planned part-weight torque direction only. This module
reads no simulator state and no privileged pose: the set-down stops when the load the arm carries drops by at
least SUPPORT_DROP_FRAC of the planned part-weight torque and stays there for SUPPORT_HOLD_S. Nothing here opens
the fingers; a timeout is a support failure and the caller holds (no release).
"""
import numpy as np

SUPPORT_DROP_FRAC = 0.5    # load drop, as a fraction of the planned part-weight torque
SUPPORT_HOLD_S = 0.1       # the drop must persist this long before the descent is stopped


class SupportDetector:
    def __init__(self, w_plan, frac=SUPPORT_DROP_FRAC, hold_s=SUPPORT_HOLD_S, residual=False):
        w = np.asarray(w_plan, float).ravel()
        n = float(np.linalg.norm(w))
        if n <= 0.:
            raise ValueError('planned part-weight torque is zero: the support detector has no reference')
        self.w_hat = w / n
        self.w_norm = n
        self.frac = float(frac)
        self.hold_s = float(hold_s)
        self.residual = bool(residual)   # DEVELOPMENT flag: measure torque minus the planned feedforward
        self.ref = None          # arm torque at the first tick of the set-down (the part is held in the air)
        self.t0 = None           # start of the current run of drop >= frac
        self.tripped = None      # time of the stop
        self.trace = []          # (t, drop fraction) per tick

    def update(self, t, tau_arm, ff_arm=None):
        """Feed one tick (time t in s, arm motor torques; planned arm feedforward at this tick when residual).
        Returns True once the support is detected."""
        tau = np.asarray(tau_arm, float).ravel()
        if self.residual:
            if ff_arm is None:
                raise ValueError('residual support detection needs the planned feedforward at each tick')
            tau = tau - np.asarray(ff_arm, float).ravel()
        if self.ref is None:
            self.ref = tau.copy()
        drop = float(np.dot(self.ref - tau, self.w_hat)) / self.w_norm
        self.trace.append((float(t), drop))
        if self.tripped is not None:
            return True
        if drop >= self.frac:
            if self.t0 is None:
                self.t0 = float(t)
            if float(t) - self.t0 >= self.hold_s - 1e-9:
                self.tripped = float(t)
                return True
        else:
            self.t0 = None
        return False
