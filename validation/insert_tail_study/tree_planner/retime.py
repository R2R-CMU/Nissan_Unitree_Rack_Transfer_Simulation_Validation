"""Retiming of a joint-space route: geometry unchanged, time per row from speed and acceleration limits.
Path parameter s (arc length, joint inf-norm per segment). Joint speed |dq_j/dt| = sdot*|dq_j|/L <= VMAX and
joint accel <= AMAX hold for every joint, since |dq_j|/L <= 1. Vertex speeds from a forward and backward pass
(v_{k+1}^2 <= v_k^2 + 2 AMAX L_k, and the mirror), v = 0 at both ends. Segments are constant-acceleration.
Limits are design values (no joint velocity or acceleration limits are in the MuJoCo model, checked); not taken
from a G1 datasheet. usage: retime(P, vmax=1.0, amax=5.0) -> t (N,), info dict"""
import numpy as np

def retime(P, vmax=1.0, amax=5.0, cols=slice(0, 9)):
    P = np.asarray(P, float); X = P[:, cols]
    dq = np.diff(X, axis=0); L = np.max(np.abs(dq), axis=1)
    keep = L > 1e-9
    n = len(P)
    v = np.zeros(n)
    v[1:n - 1] = vmax
    # forward pass: start at rest
    v[0] = 0.0
    for k in range(n - 1):
        if L[k] <= 1e-9: v[k + 1] = v[k]; continue
        v[k + 1] = min(v[k + 1], np.sqrt(v[k] ** 2 + 2 * amax * L[k]))
    # backward pass: end at rest
    v[n - 1] = 0.0
    for k in range(n - 2, -1, -1):
        if L[k] <= 1e-9: v[k] = min(v[k], v[k + 1]); continue
        v[k] = min(v[k], np.sqrt(v[k + 1] ** 2 + 2 * amax * L[k]))
    t = np.zeros(n)
    maxv = 0.0; maxa = 0.0
    for k in range(n - 1):
        if L[k] <= 1e-9:
            t[k + 1] = t[k]; continue
        v0, v1 = v[k], v[k + 1]
        a = (v1 ** 2 - v0 ** 2) / (2 * L[k])
        if abs(a) > 1e-12:
            T = (v1 - v0) / a
        else:
            T = L[k] / max(v0, 1e-9)
        t[k + 1] = t[k] + T
        maxa = max(maxa, abs(a))
        # joint speeds at the vertices of the segment (dominant joint = vmax-limited)
        vel = max(v0, v1) * np.max(np.abs(dq[k])) / L[k]
        maxv = max(maxv, vel)
    info = dict(total_s=float(t[-1]), max_joint_speed_rad_s=float(maxv), max_scalar_accel=float(maxa), vmax=vmax, amax=amax,
                note='design limits; not from a G1 datasheet; constant-acceleration segments; time from arc length')
    return t, info
