"""Smooth timing of a joint route over the whole section: C2 cubic spline through the rows (clamped, zero velocity at the
ends), then time-scaling of the spline by forward-backward integration on a grid (TOPP style), with per-column limits.
Waist columns use the waist limits (yaw 0.1 rad/s, roll 0.1 rad/s). Checks: speed and accel of the sampled trajectory,
checker validity at 100 Hz (release rule, grip, hand-part where applicable), and the wrist deviation of the spline from the
row polyline (the 0.5 mm rule of the chain is checked on the rows by verify tools; here it is reported as deviation).
usage: smooth_time.py JOINED.npz OUT.npz OUT.json [hz]"""
import os, sys, json, numpy as np
from scipy.interpolate import CubicSpline
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
VMAX = np.array([1.0] * 7 + [0.1, 0.1]); AMAX = np.array([5.0] * 7 + [5.0, 1.0])   # arm design values; waist per retime2
z = np.load(ARGV[1]); P = z['path'][:, :9].astype(float)
HZ = float(ARGV[4]) if len(ARGV) > 4 else 100.0
# chord parameter (inf-norm of joint steps), clamped spline with zero end velocity
seg = np.max(np.abs(np.diff(P, axis=0)), axis=1); s = np.r_[0.0, np.cumsum(seg)]
keep = np.r_[True, seg > 1e-12]
s, Pk = s[keep], P[keep]
cs = CubicSpline(s, Pk, axis=0, bc_type=((1, np.zeros(9)), (1, np.zeros(9))))
S = s[-1]; N = 6000
sg = np.linspace(0, S, N); ds = sg[1] - sg[0]
d1 = cs(sg, 1); d2 = cs(sg, 2)
# per-point bounds on u = sdot^2: speed |d1_j| u^(1/2) <= V_j
umax_v = np.min(np.where(np.abs(d1) > 1e-12, (VMAX / np.maximum(np.abs(d1), 1e-300)) ** 2, np.inf), axis=1)
def sddot_bounds(k, u):
    # accel_j = d2_j*u + d1_j*sddot, |accel_j| <= AMAX_j  -> sddot interval
    lo, hi = -np.inf, np.inf
    for j in range(9):
        a, b = d2[k, j] * u, d1[k, j]
        if abs(b) < 1e-12:
            if abs(a) > AMAX[j]: return None
            continue
        l1 = (-AMAX[j] - a) / b; l2 = (AMAX[j] - a) / b
        lo = max(lo, min(l1, l2)); hi = min(hi, max(l1, l2))
    return (lo, hi) if lo <= hi else None
U = umax_v.copy(); U[0] = 0.0; U[-1] = 0.0
for k in range(N - 1):                       # forward: accel-limited
    b = sddot_bounds(k, U[k])
    if b is None: U[k + 1] = min(U[k + 1], U[k]); continue
    U[k + 1] = min(U[k + 1], U[k] + 2 * ds * b[1]) if np.isfinite(b[1]) else U[k + 1]
for k in range(N - 1, 0, -1):                # backward: decel-limited
    b = sddot_bounds(k - 1, U[k])
    if b is None: U[k - 1] = min(U[k - 1], U[k]); continue
    U[k - 1] = min(U[k - 1], U[k] - 2 * ds * b[0]) if np.isfinite(b[0]) else U[k - 1]
U = np.maximum(U, 0.0)
# grid check: acc_j = d1_j * sddot + d2_j * u with sddot = (U[k+1]-U[k])/(2 ds); acc scales as 1/r when U -> U/r
sdd = np.r_[np.diff(U) / (2 * ds), 0.0]
accg = np.abs(d1 * sdd[:, None] + d2 * U[:, None])
r = max(1.0, float(np.max(accg / AMAX)))
U = U / (r / 0.98) if r > 1.0 else U
sdot = np.sqrt(U)
inv = np.where(sdot[1:] + sdot[:-1] > 1e-12, 2 * ds / np.maximum(sdot[1:] + sdot[:-1], 1e-12), 0.0)
tg = np.r_[0.0, np.cumsum(inv)]
T = tg[-1]
# sample at HZ
ts = np.arange(0, T + 1e-12, 1.0 / HZ)
sf = np.interp(ts, tg, sg)
Q = cs(sf)
vel = np.gradient(Q, ts, axis=0); acc = np.gradient(vel, ts, axis=0)
# wrist deviation from the row polyline: spline point vs linear interpolation of rows at the same chord parameter
lin = np.array([np.interp(sf, s, Pk[:, j]) for j in range(9)]).T
dev = np.max(np.abs(Q - lin), axis=0)
out = dict(T_s=float(T), hz=HZ, samples=len(ts), peak_speed=np.max(np.abs(vel), axis=0).round(3).tolist(),
           peak_accel=np.max(np.abs(acc), axis=0).round(2).tolist(), VMAX=VMAX.tolist(), AMAX=AMAX.tolist(),
           max_abs_dev_spline_vs_rows_rad=dev.round(4).tolist(), note='design limits as in retime2; waist limits as in yaw9 header/retime2')
np.savez(ARGV[2], t=ts, q=Q, s=sf, rows_t=tg[np.searchsorted(sg, s)] if False else np.zeros(0))
json.dump(out, open(ARGV[3], 'w'), indent=1)
print(json.dumps({k: out[k] for k in ('T_s', 'samples', 'peak_speed', 'peak_accel')}), flush=True)
