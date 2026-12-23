# NOT REVIEWED YET. Evaluation with simulator truth, never part of the robot's control. Local paths are arguments or
# environment variables (see --help). Prints numbers only; writes no files.
"""Shortest time for the rest of an insertion path (after the hold) under joint speed and acceleration limits, geometry unchanged (time-optimal path parameterisation, reachability passes).
usage: mintime.py PATH.npz T_FROM  -> table over limits. Offline estimate; no jerk limit, no check of balance."""
import sys, numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import linprog
import os
def need(k):
    v = os.environ.get(k)
    if v is None or v == '':
        sys.exit('missing environment variable %s: see the usage (--help)' % k)
    return v
USAGE = """Usage: python -B mintime.py PATH.npz T_FROM
Time-optimal estimate of the rest of an insertion path under joint speed and acceleration limits (offline estimate)."""
if len(sys.argv) < 3 or sys.argv[1] in ('-h', '--help'):
    print(USAGE)
    print('ended: no evaluation (give the arguments shown above)' if len(sys.argv) < 3 else 'ended: help shown')
    sys.exit(0 if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help') else 2)
P = np.load(sys.argv[1], allow_pickle=True); t = np.array(P['t'], float); q = np.array(P['q'], float); k = t >= float(sys.argv[2]); t = t[k]; q = q[k]
ds = np.linalg.norm(np.diff(q, axis=0), axis=1); keep = np.r_[True, ds > 1e-6]; q = q[keep]; s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]; L = s[-1]
u, idx = np.unique(s, return_index=True); N = 300; g = np.linspace(0, L, N + 1); sm = np.linspace(0, L, 61); f = CubicSpline(sm, np.array([np.interp(sm, u, q[idx, j]) for j in range(q.shape[1])]).T); q1 = f(g, 1); q2 = f(g, 2); print('rest %.2f s in the file, joint path length %.3f rad, deviation of the smoothed curve %.2f mrad' % (t[-1] - t[0], L, 1e3 * abs(f(u) - q[idx]).max()))
def topp(V, A):
    h = L / N; xm = np.min(np.where(abs(q1) > 1e-9, (V / np.maximum(abs(q1), 1e-9)) ** 2, 1e9), axis=1)
    def rng(i, x):  # admissible u at x
        lo, hi = -1e9, 1e9
        for a, b in zip(q1[i], q2[i]):
            if abs(a) < 1e-9:
                if abs(b * x) > A: return 1, -1
                continue
            l, r = sorted(((-A - b * x) / a, (A - b * x) / a)); lo = max(lo, l); hi = min(hi, r)
        return lo, hi
    K = np.zeros(N + 1)                       # largest controllable x (backward), bisection because the set is an interval from 0
    for i in range(N - 1, -1, -1):
        lo, hi = 0., min(xm[i], 1e6)
        def ok(x): a, b = rng(i, x); return a <= b and x + 2 * h * a <= K[i + 1] + 1e-12 and x + 2 * h * b >= 0
        if ok(hi): K[i] = hi; continue
        for _ in range(50):
            m = (lo + hi) / 2
            if ok(m): lo = m
            else: hi = m
        K[i] = lo
    x = np.zeros(N + 1)
    for i in range(N): a, b = rng(i, x[i]); x[i + 1] = max(0, min(K[i + 1], x[i] + 2 * h * b))
    v = np.sqrt(np.maximum(x, 0)); return sum(2 * h / max(v[i] + v[i + 1], 1e-9) for i in range(N))
for V, A in ((.85, .8), (.65, .8), (.85, 1.2), (.85, 2.0), (1.2, 2.0)): print('speed %.2f rad/s, acceleration %.1f rad/s2: %.2f s' % (V, A, topp(V, A)))
