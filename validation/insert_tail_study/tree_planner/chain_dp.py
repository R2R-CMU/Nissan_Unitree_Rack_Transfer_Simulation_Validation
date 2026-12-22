"""Least-motion chain through the goal set (function of any goal set npz and any start arm): dynamic programming over knots.
State = (knot k, goal node n) with arm path_arm[n][k] (chain node that meets the wrist rule at that knot). Transition k -> k+1
between any two states with max joint step <= STEP (0.15 rad) and cost = sum |dq| (joint motion). Start: the state at the
start knot whose arm equals the given start arm. Returns the arm per knot (start knot .. REL).
usage: chain_dp.py GS.npz START_KNOT START_ARM7(comma) OUT.npz"""
import sys, numpy as np
ARGV = list(sys.argv)
g = np.load(ARGV[1]); k0 = int(ARGV[2]); a0 = np.array([float(x) for x in ARGV[3].split(',')]); OUT = ARGV[4]
PA = g['path_arm']; REL = int(g['REL']); STEP = 0.15
knots = list(range(k0 + 1, REL + 1))
def states(k):
    ok = np.where(np.all(np.isfinite(PA[:, k, :]), axis=1))[0]
    return ok, PA[ok, k, :]
cost = {}; back = {}
ids0 = np.array([0]); A0 = a0[None, :]
prev_ids, prev_A = np.array([-1]), A0; prev_cost = np.array([0.0])
hist = [(prev_ids, prev_A, prev_cost, np.array([-1]))]
for k in knots:
    ids, A = states(k)
    if len(ids) == 0:
        raise SystemExit('no goal node at knot %d' % k)
    D = np.max(np.abs(A[:, None, :] - prev_A[None, :, :]), axis=2)            # inf-norm step
    C = np.sum(np.abs(A[:, None, :] - prev_A[None, :, :]), axis=2)            # joint motion
    T = np.where(D <= STEP, prev_cost[None, :] + C, np.inf)
    best = np.argmin(T, axis=1); bc = T[np.arange(len(ids)), best]
    ok = np.isfinite(bc)
    if not np.any(ok):
        raise SystemExit('chain blocked at knot %d (no step <= %.2f rad)' % (k, STEP))
    hist.append((ids, A, bc, best))
    prev_ids, prev_A, prev_cost = ids[ok], A[ok], bc[ok]
    hist[-1] = (ids, A, bc, best)
# backtrack from the cheapest final state
kk = len(hist) - 1
ids, A, bc, best = hist[kk]
i = int(np.argmin(bc)); total = float(bc[i]); path = []
for kk in range(len(hist) - 1, 0, -1):
    ids, A, bc, best = hist[kk]
    path.append((knots[kk - 1], int(ids[i]), A[i].copy()))
    i = int(best[i])
path.reverse()
arms = {k: a for k, n, a in path}; nodes = {k: n for k, n, a in path}
np.savez(OUT, knot=np.array([k for k, _, _ in path]), node=np.array([n for _, n, _ in path]),
         arm=np.array([a for _, _, a in path]), total_cost=total, REL=REL, start_knot=k0)
print('chain knots', k0 + 1, '..', REL, 'total joint motion (sum |dq|, rad) %.3f' % total, 'nodes used', len(set(nodes.values())), flush=True)
