"""Where the time goes: per section, path length per column (sum of |dq|) vs net change; limiting joint per segment."""
import sys, json, numpy as np
from retime2 import retime2, default_limits
P = np.load(sys.argv[1])['path'][:, :9].astype(float)
kn = np.load(sys.argv[1])['knot'] if 'knot' in np.load(sys.argv[1]).files else None
n = len(P); dq = np.diff(P, axis=0)
vmax, amax = default_limits()
t, info = retime2(P)
seg = info['seg']
secs = {'search': range(0, 13), 'chain': range(13, n - 1)}
for name, rng in secs.items():
    rng = list(rng)
    sabs = np.abs(dq[rng]).sum(axis=0); snet = np.abs(P[rng[-1] + 1] - P[rng[0]])
    print(name, 'sum|dq|', np.round(sabs, 2).tolist(), 'net', np.round(snet, 2).tolist(), flush=True)
    print(name, 'zigzag ratio (sum|dq|/|net|)', np.round(sabs / np.maximum(snet, 1e-9), 1).tolist(), flush=True)
T = seg[:, 0]
order = np.argsort(-T)[:10]
for k in order:
    L = seg[k, 3]; frac = np.abs(dq[k]) / max(L, 1e-12)
    lim_v = vmax / np.maximum(frac, 1e-12); lim_a = amax / np.maximum(frac, 1e-12)
    jv = int(np.argmin(lim_v)); ja = int(np.argmin(lim_a))
    print('seg', int(k), 'T %.3f' % T[k], 'L %.3f' % L, 'limit joint(speed)', jv, 'limit joint(accel)', ja, flush=True)
print('total', round(float(t[-1]), 3), 'segments', int((seg[:, 0] > 0).sum()), flush=True)
