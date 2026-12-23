"""TRIM_ONE_LEG2_VIS (default off): leg-2 lateral observation, odometry propagation, S-curve reference and gate.

Pure functions and a small state object; no simulator field and no truth is read. An observation may come from
either source (tag board or depth rack fit): the caller passes rack-frame lateral error, heading, range, time and
validity. Short-term odometry increments carry the observation forward to the present; accumulated odometry drift
is never used for the stop (the observation replaces it).

Frame: e = goal_y - y (m, + = left) in the rack frame; psi = heading (rad, + = left); v = forward speed (m/s).
Model basis (kinematic, DOCK_NOTES 2026-12-22 "S-curve"): at 0.28 m/s with usable yaw rate w = g * 0.32 and
d = 0.69 m the sideways gain of a symmetric heading triangle is about w d^2 / (4 v).
"""
import math
import os

import numpy as np

ENV = 'TRIM_ONE_LEG2_VIS'


def enabled():
    return os.environ.get(ENV, '0') == '1'


# Gate from the Monte Carlo of the kinematic model (60 draws per point, gain 0.65 to 0.95, latency 0.2 s, observation
# noise 1 cm and 0.5 deg, start shift 0.06 to 0.12 m right): pre-shift lateral error band that lands in window (2 cm, 3 deg)
# in at least 95 % of draws at 0.28 m/s with start heading 0 to 3 deg. Working values; see DOCK_NOTES.
GATE_E_LO = float(os.environ.get('TRIM_ONE_LEG2_E_LO', '-0.16'))
GATE_E_HI = float(os.environ.get('TRIM_ONE_LEG2_E_HI', '-0.14'))
GATE_PSI_RAD = math.radians(float(os.environ.get('TRIM_ONE_LEG2_PSI_DEG', '3')))
MAX_AGE_S = 0.3          # an observation older than this is not used (the odometry carry is limited to it)
PSI_MAX_RAD = math.radians(20.)


def triangle_ref(e, d_rem, w, v):
    """Heading reference of the symmetric S-curve (triangle profile at usable yaw rate w) that ends at heading 0 and
    lateral error 0 after distance d_rem at speed v. Solves e = psi_p * (d - v * psi_p / w) for psi_p, then falls
    linearly to 0 over the last v * psi_p / w metres. Returns the reference heading (rad)."""
    if d_rem <= 1e-3 or w <= 0 or v <= 0:
        return 0.0
    a, b, c = v / w, -d_rem, float(e)
    disc = b * b - 4 * a * c
    if disc < 0:
        return float(np.clip(math.copysign(PSI_MAX_RAD, e), -PSI_MAX_RAD, PSI_MAX_RAD))
    roots = [(-b - math.sqrt(disc)) / (2 * a), (-b + math.sqrt(disc)) / (2 * a)]
    pp = min(roots, key=abs)
    pp = float(np.clip(pp, -PSI_MAX_RAD, PSI_MAX_RAD))
    r_fall = v * abs(pp) / w
    if abs(pp) < 1e-9 or d_rem >= r_fall:
        return pp
    return pp * d_rem / r_fall


def max_sideways(d, v, w):
    """Sideways change of the symmetric triangle with no hold (the formula of the brief): w d^2 / (4 v)."""
    return w * d * d / (4.0 * v)


def in_gate(e, psi):
    """True when the pre-shift lateral error is in the gate band and the heading is within the gate."""
    return GATE_E_LO <= float(e) <= GATE_E_HI and abs(float(psi)) <= GATE_PSI_RAD


class Leg2Track:
    """Holds the last valid observation and carries it forward with odometry increments."""

    def __init__(self):
        self.e = None          # rack-frame lateral error (m) at self.t
        self.psi = None        # heading (rad) at self.t
        self.r = None          # range (m) at self.t
        self.t = None          # time of the observation (s); advanced by propagate()
        self.source = None     # 'tag' or 'depth' (for the record)
        self.n_valid = 0
        self.n_invalid = 0

    def observe(self, t, e, psi, r, valid=True, source='depth'):
        if not valid or e is None or psi is None or not all(math.isfinite(float(x)) for x in (e, psi)):
            self.n_invalid += 1
            return False
        self.e, self.psi, self.r, self.t, self.source = float(e), float(psi), float(r) if r is not None else None, float(t), source
        self.n_valid += 1
        return True

    def propagate(self, t_now, speed, yaw_rate):
        """Carry the last observation to t_now with the commanded forward speed and the measured yaw rate
        (short-term odometry). Returns (e, psi) or None when there is no observation or it is too old."""
        if self.t is None:
            return None
        dt = float(t_now) - self.t
        if dt < 0 or dt > MAX_AGE_S:
            return None
        e, psi = self.e, self.psi
        steps = max(1, int(round(dt / 0.01)))
        h = dt / steps
        for _ in range(steps):
            psi += float(yaw_rate) * h
            e -= float(speed) * math.sin(psi) * h
        self.t = float(t_now)
        self.e, self.psi = e, psi
        return e, psi

    def gate(self, t_now, speed, yaw_rate):
        """Gate on the propagated observation. Returns (ok, reason, e, psi)."""
        est = self.propagate(t_now, speed, yaw_rate)
        if est is None:
            return False, 'no valid rack observation', None, None
        e, psi = est
        if in_gate(e, psi):
            return True, 'in gate', e, psi
        return False, 'outside gate (e %.3f m, heading %.1f deg)' % (e, math.degrees(psi)), e, psi
