"""Timed dense check of a joined route at a control rate, with per-row fingers and the two part cases.
Profile per segment from retime2 (rest-to-rest, constant accel, optional cruise). Joint positions: linear in arc length.
Case A: part as in the route. Case B: from the first opening row, part at its rest height (offset -gap).
Release rule for rows of knot >= 66 and for all opening/retreat rows.
Measures joint speed and acceleration from the sampled trajectory (all 9 columns).
usage: timed_join_check.py JOINED.npz ROUTE_V3.npz OUT.json [hz]"""
import os, sys, json, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
from join_common import frozen_poses, setup_row
from retime2 import retime2
z = np.load(ARGV[1]); v3 = np.load(ARGV[2])
P = z['path']; F = z['finger']; sec = z['section']; kn = z['knot']; base = np.array(z['base'], float)
GAP = float(v3['gap_to_shelf_mm'][-1]) * 1e-3
HZ = float(ARGV[4]) if len(ARGV) > 4 else 100.0; dt = 1.0 / HZ
t_rows, info = retime2(P)
seg = info['seg']; dq = np.diff(P[:, :9], axis=0)
ts = np.arange(0.0, t_rows[-1] + 1e-12, dt)
S = []; SEG = []
for tt in ts:
    k = int(np.searchsorted(t_rows, tt, side='right') - 1); k = min(max(k, 0), len(P) - 2)
    while k < len(P) - 2 and t_rows[k + 1] <= tt and seg[k, 3] == 0:
        k += 1
    T, sa, sv, L = seg[k]
    if L <= 0:
        S.append(P[k, :9].copy()); SEG.append(k); continue
    tau = min(max(tt - t_rows[k], 0.0), T)
    ta = sv / sa                                   # time to reach cruise speed
    if sa * ta * ta < L - 1e-12:                   # trapezoid: accelerate, cruise, decelerate
        if tau <= ta:
            s = 0.5 * sa * tau * tau
        elif tau <= T - ta:
            s = 0.5 * sa * ta * ta + sv * (tau - ta)
        else:
            r = T - tau; s = L - 0.5 * sa * r * r
    else:                                          # triangular: accelerate to the midpoint, then decelerate
        Th = T / 2
        s = 0.5 * sa * tau * tau if tau <= Th else L - 0.5 * sa * (T - tau) ** 2
    s = min(max(s, 0.0), L)
    S.append(P[k, :9] + dq[k] * (s / L)); SEG.append(k)
S = np.array(S)
vel = np.diff(S, axis=0) / dt; acc = np.diff(vel, axis=0) / dt
chk = Checker(base, -0.20)
LAST = int(np.where(sec == 'entry')[0][-1])
POSES = frozen_poses(chk, P[LAST], GAP)
res = {}
for case in ('A', 'B'):
    bad = []
    for i, q in enumerate(S):
        k = SEG[i]
        setup_row(chk, k, str(sec[k]), int(kn[k]), F[k], case, POSES)
        ok, reason = chk.check(np.r_[q[:7], q[7], q[8]])
        if not ok:
            bad.append(dict(i=i, t=round(float(ts[i]), 3), row=int(k), section=str(sec[k]), reason=str(reason)[:120]))
    res[case] = dict(samples=len(S), invalid=len(bad), first_invalid=bad[:6], last_invalid_t=(bad[-1]['t'] if bad else None))
    print('CASE', case, 'samples', len(S), 'invalid', len(bad), flush=True)
chk.part_offset = None; chk.finger = None; chk.frozen_pose = None
out = dict(hz=HZ, total_s=float(t_rows[-1]), cases=res, peak_joint_speed_sampled=float(np.max(np.abs(vel))),
           peak_joint_accel_sampled=float(np.max(np.abs(acc))), peak_per_joint_accel_sampled=np.max(np.abs(acc), axis=0).round(3).tolist(),
           limits=dict(vmax=info['vmax'], amax=info['amax']), gap_mm=GAP * 1e3)
json.dump(out, open(ARGV[3], 'w'), indent=1, default=str)
print(json.dumps({k: out[k] for k in ('total_s', 'peak_joint_speed_sampled', 'peak_joint_accel_sampled')}), flush=True)
