"""Gyro bias from a detected standstill (policy side). Default off: nothing calls this; the caller wiring is a separate change.

The standstill is detected only from the robot's own signals: encoder joint positions over a full window (every joint's
span below POS_SPAN_RAD), the gyro spread over the window, and both feet loaded (each leg's largest torque at least
LEG_LOAD_MIN_NM). No simulator truth.
Limits (stated, not fixed here):
- A slow base rotation with the joints still is taken as bias (the detector sees a standstill, not a stationary base).
- Slow joint motion below POS_SPAN_RAD over the window is admitted: a 0.002 rad span over 3 s is about 0.04 deg/s of
  apparent rate, so the bias error from this path is up to that size; a span of 0.02 rad admitted 1 deg/s for all joints.
- The load test uses the largest leg torque; a leg held in the air in a raised pose can pass it (a hip torque of about 9 Nm
  was measured for a raised-step pose), so the load signal needs a better definition before the caller is wired.
- Thresholds are ASSUMED until measured on the robot.
"""
from collections import deque

import numpy as np

POS_SPAN_RAD = 0.002         # max span of each joint position over the window (ASSUMED; a 0.018 rad ramp in 3 s gave 0.34 deg/s at 0.02)
GYRO_SD_MAX_RAD_S = 0.02     # gyro sd over the window, per axis (ASSUMED; above the medium-profile white noise)
LEG_LOAD_MIN_NM = 5.0        # each leg: max |leg torque| over its six joints (ASSUMED)


class StandstillBias:
    """Feed one sample per control tick; bias() returns the mean gyro over a full still window, else None.
    bias() costs about 2 ms: call it at the window rate, not every tick."""

    def __init__(self, window_s=3.0, dt=0.001, pos_span=POS_SPAN_RAD, gyro_sd_max=GYRO_SD_MAX_RAD_S, leg_min=LEG_LOAD_MIN_NM):
        self.n = int(round(window_s / dt))
        self.pos_span = float(pos_span); self.gyro_sd_max = float(gyro_sd_max); self.leg_min = float(leg_min)
        self.gyro = deque(maxlen=self.n); self.q = deque(maxlen=self.n); self.loaded = deque(maxlen=self.n)

    def push(self, joints43, gyro3, legs12):
        legs = np.asarray(legs12, float)
        g = np.asarray(gyro3, float)
        loaded = bool(np.max(np.abs(legs[:6])) >= self.leg_min and np.max(np.abs(legs[6:12])) >= self.leg_min
                      and np.all(np.isfinite(g)))
        q = np.asarray(joints43, float)
        if not np.all(np.isfinite(q)):
            loaded = False                                   # a non-finite sample refuses the window
        self.gyro.append(g.copy()); self.q.append(np.where(np.isfinite(q), q, 0.0).copy()); self.loaded.append(loaded)

    def bias(self):
        """Mean gyro (rad/s, sensor frame) over the window, or None unless the whole window has both feet loaded, every joint
        within POS_SPAN_RAD, and the gyro spread within GYRO_SD_MAX_RAD_S."""
        if len(self.gyro) < self.n or not all(self.loaded):
            return None
        Q = np.asarray(self.q, float)
        if np.any(Q.max(axis=0) - Q.min(axis=0) > self.pos_span):
            return None
        G = np.asarray(self.gyro, float)
        if np.any(G.std(axis=0) > self.gyro_sd_max):
            return None
        return G.mean(axis=0)
