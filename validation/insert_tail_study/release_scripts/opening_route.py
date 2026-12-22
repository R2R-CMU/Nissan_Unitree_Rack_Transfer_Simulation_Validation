"""Item 1 (geometry): opening route from the CLOSED grip (snapshot / held fingers) to the thumb_0-low posture (thumb_0 lower limit,
thumb_1 and thumb_2 lower limit, the posture with 18 complete exits), other fingers to POST. Hand fixed; part in two poses:
held (upright, pre-opening state of the registered hold, b = 3) and leaned at rest (end-of-rest state, b = 3).
Routes: (a) thumb_1/2 first then thumb_0; (b) thumb_0 first then thumb_1/2; (c) grid search (BFS) over the three thumb joints,
collision-free at every node (signed clearance >= 0). Penetration = negative signed clearance. Scratch."""
import json
exec(open('escape2.py').read().split('\ndef main():')[0])
RACKT = {k: v['rack_translation_mm'] for k, v in json.load(open('retreat_first.json')).items()}
REL = np.load('drop_scn2_state.npy')
b = 3
set_rack_t(np.array(RACKT[str(b)], float) * 1e-3)
mj.mj_setState(M, D, REL, SPEC); mj.mj_forward(M, D)
for s in range(1000): ctrl(D, TGT.copy(), LAST_CMD[FI], LAST_FF[FI])
held_q = D.qpos[QA[FI]].copy()
st_pre = np.zeros(mj.mj_stateSize(M, SPEC)); mj.mj_getState(M, D, st_pre, SPEC)
TH_TGT = np.array([LIMS[0][0], LIMS[1][0], LIMS[2][0]])
def full_q(th, rest_frac):
    q = held_q + (POST_F - held_q) * rest_frac
    q[:3] = th
    return q
def eval_path(qs, bp, bm, pW):
    mp = 1e9; mr = 1e9; worst = None
    for q in qs:
        D.qpos[QA[FI]] = q; mj.mj_kinematics(M, D)
        bp2, bm2, pW2 = hand_base()
        cp, pr = clearance(PART_G, cut=0.02); cr, _ = clearance(OBS_RK, cut=0.035)
        if cp * 1e3 < mp: mp = cp * 1e3; worst = pr
        mr = min(mr, cr * 1e3)
    return round(mp, 3), round(mr, 3), worst
def route_path(order):
    qs = []
    n = 40
    for k in range(n + 1):
        f = k / n
        if order == 'a':
            th = held_q[:3] + (TH_TGT - held_q[:3]) * np.array([min(1, 2 * f), min(1, 2 * f), max(0, 2 * f - 1)])
            # thumb_1 and thumb_2 move in the first half, thumb_0 in the second half
            th = np.array([held_q[0] + (TH_TGT[0] - held_q[0]) * max(0, 2 * f - 1), held_q[1] + (TH_TGT[1] - held_q[1]) * min(1, 2 * f), held_q[2] + (TH_TGT[2] - held_q[2]) * min(1, 2 * f)])
        else:
            th = np.array([held_q[0] + (TH_TGT[0] - held_q[0]) * min(1, 2 * f), held_q[1] + (TH_TGT[1] - held_q[1]) * max(0, 2 * f - 1), held_q[2] + (TH_TGT[2] - held_q[2]) * max(0, 2 * f - 1)])
        qs.append(full_q(th, f))
    return qs
def grid_route(res=0.05):
    """BFS over the three thumb joints (other fingers follow linearly with the thumb progress), collision-free nodes."""
    from collections import deque
    lo = [LIMS[i][0] for i in range(3)]; hi = [LIMS[i][1] for i in range(3)]
    shape = [int(round((hi[i] - lo[i]) / res)) + 1 for i in range(3)]
    def to_th(idx): return np.array([lo[i] + idx[i] * res for i in range(3)])
    def node_ok(idx):
        th = to_th(idx); f = 0.0
        # the other fingers at the closed grip until the thumb is at the target fraction; use POST-based fraction of thumb progress
        q = full_q(np.clip(th, [LIMS[i][0] for i in range(3)], [LIMS[i][1] for i in range(3)]), 1.0)
        D.qpos[QA[FI]] = q; mj.mj_kinematics(M, D)
        cp, _ = clearance(PART_G, cut=0.02); cr, _ = clearance(OBS_RK, cut=0.035)
        return cp >= 0 and cr >= 0
    def idx_of(th): return tuple(int(round((th[i] - lo[i]) / res)) for i in range(3))
    start = idx_of(held_q[:3]); goal = idx_of(TH_TGT)
    start = tuple(min(max(s, 0), shape[i] - 1) for i, s in enumerate(start)); goal = tuple(min(max(g, 0), shape[i] - 1) for i, g in enumerate(goal))
    prev = {start: None}; dq = deque([start]); found = False
    while dq:
        cur = dq.popleft()
        if cur == goal: found = True; break
        for dd in itertools.product([-1, 0, 1], repeat=3):
            if dd == (0, 0, 0): continue
            nx = tuple(cur[i] + dd[i] for i in range(3))
            if any(nx[i] < 0 or nx[i] >= shape[i] for i in range(3)) or nx in prev: continue
            if not node_ok(nx): continue
            prev[nx] = cur; dq.append(nx)
    if not found: return None
    path = []; c = goal
    while c is not None: path.append(c); c = prev[c]
    path = path[::-1]
    return [full_q(to_th(p), 1.0) for p in path], len(path)
import itertools
out = {}
for pose_name, state in (('held_upright_pre_opening', st_pre), ('leaned_at_rest', np.load(f'end_rest_b{b}.npy'))):
    mj.mj_setState(M, D, state, SPEC); mj.mj_forward(M, D)
    rec = {}
    for order in ('a', 'b'):
        qs = route_path(order)
        rec[f'route_{order}'] = dict(zip(('min_part_mm', 'min_rack_kit_mm', 'pair_at_min'), eval_path(qs, None, None, None)))
    g = grid_route()
    if g is None:
        rec['route_c_bfs'] = 'no collision-free thumb grid path at 0.05 rad resolution'
    else:
        qs, n = g
        rec['route_c_bfs'] = dict(zip(('min_part_mm', 'min_rack_kit_mm', 'pair_at_min'), eval_path(qs, None, None, None)), nodes=n)
    out[pose_name] = rec
    print(pose_name, rec, flush=True)
json.dump(out, open('opening_route.json', 'w'), indent=1, default=str)
print('done', flush=True)
