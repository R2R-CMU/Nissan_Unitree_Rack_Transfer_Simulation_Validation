"""Retiming with stop at every row (rest-to-rest per segment): no velocity jump at a row, so joint acceleration is bounded
inside each segment. Per-column limits: VMAX (rad/s) and AMAX (rad/s^2) for the 7 arm joints and the waist columns.
Waist yaw rate 0.1 rad/s is the limit stated in the header of stance/yaw9.py; the other limits are design values
(MuJoCo model has no joint velocity or acceleration limits; checked). Segment motion: s = arc length, joint j moves
dq_j * s/L; limits give sdot <= min_j VMAX_j*L/|dq_j| and sddot <= min_j AMAX_j*L/|dq_j|. Rest-to-rest profile
(triangular if the peak speed is not reached, else trapezoidal). Returns times t (N,) and info.
usage: retime2(P, vmax_cols, amax_cols) -> t, info"""
import numpy as np

ARM_V, ARM_A = 1.0, 5.0          # design values for the 7 arm joints
YAW_V = 0.1                      # waist yaw rate, from stance/yaw9.py header
ROLL_V, ROLL_A = 0.1, 1.0        # waist roll: no source stated; set conservative (see addendum)
def default_limits():
    vmax = np.array([ARM_V] * 7 + [YAW_V, ROLL_V]); amax = np.array([ARM_A] * 7 + [5.0, ROLL_A])
    return vmax, amax

def retime2(P, vmax=None, amax=None):
    P = np.asarray(P, float); X = P[:, :9]
    if vmax is None or amax is None:
        vmax, amax = default_limits()
    n = len(P); dq = np.diff(X, axis=0); L = np.max(np.abs(dq), axis=1)
    t = np.zeros(n); peak = np.zeros(9); peak_a = np.zeros(9)
    seg = np.zeros((n - 1, 4))   # per segment: T, sa (accel), sv (cruise speed), L
    for k in range(n - 1):
        if L[k] <= 1e-12:
            t[k + 1] = t[k]; seg[k] = [0, 0, 0, 0]; continue
        frac = np.abs(dq[k]) / L[k]                      # joint j speed = sdot*frac_j
        with np.errstate(divide='ignore'):
            sv = np.where(frac > 1e-12, vmax / np.maximum(frac, 1e-300), np.inf).min()
            sa = np.where(frac > 1e-12, amax / np.maximum(frac, 1e-300), np.inf).min()
        vpk = min(sv, np.sqrt(sa * L[k]))               # triangular if sqrt(sa*L) <= sv
        if vpk >= sv - 1e-12:                           # trapezoid: accelerate to sv, cruise, decelerate
            ta = sv / sa; s_acc = 0.5 * sa * ta * ta
            Tc = max(0.0, (L[k] - 2 * s_acc) / sv); T = 2 * ta + Tc; vmx = sv
        else:
            T = 2 * np.sqrt(L[k] / sa); vmx = sa * T / 2
        t[k + 1] = t[k] + T
        seg[k] = [T, sa, sv if vpk >= sv - 1e-12 else vmx, L[k]]
        peak = np.maximum(peak, vmx * frac); peak_a = np.maximum(peak_a, sa * frac)
    info = dict(seg=seg, peak_joint_speed=peak.tolist(), peak_joint_accel=peak_a.tolist(), total_s=float(t[-1]),
                vmax=np.asarray(vmax).tolist(), amax=np.asarray(amax).tolist(), rows_stop=True,
                note='stop at every row (zero velocity at rows); design values except waist yaw 0.1 rad/s (yaw9 header)')
    assert len(t) == len(P) and np.all(np.diff(t) >= 0) and t[0] == 0.0
    return t, info
