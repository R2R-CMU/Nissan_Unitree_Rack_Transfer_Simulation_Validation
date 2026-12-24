"""Library of nominal insertion paths for a slot, made BEFORE the work from design data only (offline, minutes per stand). Development.

One entry = one stand in front of the rack: stage 1 (part from the arrival posture along named key poses to the waiting pose in front of the
opening) and stage 2 (slot_plan: correction, entry to the 0.20 m stop, entry to full depth). The posture family of the arm is chosen in ONE
search over both stages, so a change of the family lies in stage 1, outside the rack and before the first image.
Rule: every candidate has to keep all rules of slot_plan and the launch rule of both legs; then the smallest lean of the waist, then the largest
remainder of the launch rule, then the largest distance of the soles (load split). No simulator state, no recording is read."""
import time

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot, RotationSpline

from . import slot_plan as SP

DRIFT_LAUNCH, PART_MM, HAND_MM, HAND_LEFT = SP.DRIFT, SP.PART_MM, SP.HAND_MM, SP.HAND_LEFT       # launch rule, see slot_plan
PICTURE_MIN_S = 0.5                                                    # earliest second image after the 0.20 m stop (rest test over 0.1 s): a stand must keep leg 1 at least with this
V_STAGE1 = 0.60                                                      # speed limit of stage 1 [rad/s]
CELL = 0.06                                                          # one posture per cell of this size in every joint [rad]
STEP = 0.35                                                          # largest joint change between two stations of a chain [rad]


class KeyPath:
    """Part path of stage 1: named key poses in the rack frame (position of the part origin [m], turn against level [rad], share of the time).
    The start is moved to the real part pose; the difference fades out over the first quarter."""

    def __init__(self, share, pos, turn):
        self.s = np.asarray(share, float); R = Rot.from_rotvec(np.asarray(turn, float)); self.p = CubicSpline(self.s, np.asarray(pos, float), bc_type='clamped'); self.r = RotationSpline(self.s, R)

    def poses(self, u, T_start):
        """Part poses (n, 4, 4) at the time shares u, from T_start on."""
        u = np.atleast_1d(np.asarray(u, float)); s = np.clip(u, 0, 1); f = 1 - SP.ramp01(np.clip(s / 0.25, 0, 1)); R0 = self.r(0.0); dR = (Rot.from_matrix(T_start[:3, :3] @ SP.R_LEVEL.T) * R0.inv()).as_rotvec(); dp = T_start[:3, 3] - self.p(0.0)
        T = np.tile(np.eye(4), (len(s), 1, 1)); T[:, :3, 3] = self.p(s) + f[:, None] * dp; T[:, :3, :3] = (Rot.from_rotvec(f[:, None] * dR) * self.r(s)).as_matrix() @ SP.R_LEVEL; return T


def launch_left(geo, r, row0_s, picture_s, still_s):
    """Remainder of the launch rule [mm] for both legs of a stage 2 path (leg 1 to the end of its stop = start of leg 2: picture_s + row0_s; leg 2 to the end of the standstill still_s at full depth): part and hand."""
    out = {}
    for leg, a, b in ((1, 0, r['stop_row']), (2, r['go_row'], len(r['q']) - 1)):
        d = SP.raw_distances(geo, r, np.unique(np.r_[np.arange(a, b, 5), b])); t = row0_s + (b - a) * SP.ROW_S + (picture_s + row0_s if leg == 1 else still_s)
        out[leg] = dict(part=min(d['part_y+'], d['part_y-'], d['part_z-']) - PART_MM - DRIFT_LAUNCH * t - SP.MEAS_ERR, hand=d['hand'] - HAND_MM - HAND_LEFT, t_moving=(b - a) * SP.ROW_S, mm=d)
    return out


def chains(geo, base, W, st, q_start, n=700, seed=5, ways=4, budget=300, verbose=False):
    """Chains of arm postures along the stations st = [(time, part pose, posture, weight)], from q_start to an allowed posture at full depth.
    Postures are made from random starts at full depth and then backwards, and from q_start forwards; links join postures of neighbouring stations
    with no joint change above STEP. The chain with the smallest weighted sum of (joint change)^2 / time is found by dynamic programming;
    its postures and the posture half way of every link are tested against the distance rules, refused ones are taken out. Yields joints."""
    rng = np.random.default_rng(seed); K = len(st); Wi = np.linalg.inv(W); G = [x[1] @ Wi for x in st]; pos, quat = base[:3, 3], Rot.from_matrix(base[:3, :3]).as_quat()[[3, 0, 1, 2]]; lo, hi = geo.lo, geo.hi

    say = (lambda x: print(x, flush=True)) if verbose else (lambda x: None)

    def solve(k, Q0, sv_min=SP.SV_MIN + 0.002, waist=SP.WAIST_BOUND - 0.001):
        Q, hit, sv = SP._ik_many(geo, np.clip(Q0, lo, hi), st[k][2], base, G[k], 30); ok = hit & (sv >= sv_min) & (np.abs(Q[:, 7]) <= waist); return Q[ok], sv[ok]

    def around(A, m):
        return np.vstack([A[rng.integers(0, len(A), m)] + rng.normal(0, s, (m, 8)) for s in (0.02, 0.12, 0.3)])

    def thin(Q, sv, parents, cap=2500):                                        # linked to a parent, one posture per small cell: even cover of the two free directions
        if not len(Q):
            return Q, sv
        d = cKDTree(parents).query(Q, p=np.inf, distance_upper_bound=STEP)[0]; ok = np.flatnonzero(np.isfinite(d)); ok = ok[np.sort(np.unique(np.floor(Q[ok] / CELL), axis=0, return_index=True)[1])]; ok = ok if len(ok) <= cap else rng.choice(ok, cap, replace=False); return Q[ok], sv[ok]
    E, e = solve(K - 1, lo + rng.random((6 * n, 8)) * (hi - lo), SP.END_SV + 0.0003, SP.END_WAIST - 0.003)
    say('    postures at full depth: %d' % len(E))
    if not len(E):
        return
    N = [([], []) for _ in range(K)]; A = E; N[-1][0].append(E); N[-1][1].append(e)
    for k in range(K - 2, 0, -1):                                              # backwards from full depth
        Q, sv = thin(*solve(k, around(A, n)), A)
        if not len(Q):
            break
        o = rng.permutation(len(Q)); A = Q[o]; N[k][0].append(A); N[k][1].append(sv[o])
    A = q_start[None]
    for k in range(1, K - 1):                                                  # forwards from the start
        Q, sv = thin(*solve(k, around(A, n)), A)
        if not len(Q):
            break
        o = rng.permutation(len(Q)); A = Q[o]; N[k][0].append(A); N[k][1].append(sv[o])
    say('    postures per station: ' + ' '.join(str(sum(len(x) for x in a)) for a, _ in N[1:]))
    if any(not a for a, _ in N[1:]):
        return
    X = [q_start[None]] + [np.vstack(a) for a, _ in N[1:]]; V = [np.ones(1)] + [np.concatenate(b) for _, b in N[1:]]; nb = [None]
    for k in range(1, K):
        d, j = cKDTree(X[k - 1]).query(X[k], k=min(40, len(X[k - 1])), p=np.inf, distance_upper_bound=STEP); d, j = d.reshape(len(X[k]), -1), j.reshape(len(X[k]), -1); ok = np.isfinite(d); j = np.where(ok, j, 0)
        nb.append((j, np.where(ok, st[k][3] * ((X[k][:, None] - X[k - 1][j]) ** 2).sum(2) / max(st[k][0] - st[k - 1][0], 0.05), np.inf)))
    why = {}; shut = [np.where(v < 0.045, 0.02 * ((0.045 - v) / 0.01) ** 2, 0.0) for v in V]; seen = {}

    def allowed(k, q, half=False):
        key = (k, half, q.tobytes())
        if key not in seen:
            T, po = st[k][1], st[k][2]; v = True
            if half:                                                           # between station k - 1 and k: the target half way
                Ta = st[k - 1][1]; T = np.eye(4); w = Rot.from_matrix(st[k][1][:3, :3] @ Ta[:3, :3].T).as_rotvec(); T[:3, :3] = Rot.from_rotvec(w / 2).as_matrix() @ Ta[:3, :3]; T[:3, 3] = (Ta[:3, 3] + st[k][1][:3, 3]) / 2
                Q, hit, sv = SP._ik_many(geo, q[None], po, base, T @ Wi, 30); v = bool(hit[0] and sv[0] >= SP.SV_MIN and np.abs(Q[0] - q).max() <= 0.3); q = Q[0]
            if not v:
                why[k, 'half way'] = why.get((k, 'half way'), 0) + 1
            if v:
                SP.set_row(geo, q, po, pos, quat, T); skip = dict(own_links=geo.own[2], wrist_links=geo.wrist_pairs[2])
                for g, A_, B_ in (('forearm_rack', geo.fore, geo.rack), ('own_links', *geo.own[:2]), ('wrist_links', *geo.wrist_pairs[:2]), ('arm_body', geo.fore, geo.trunk), ('rest_rack', geo.rest, geo.rack), ('part_body', geo.part, geo.trunk + geo.shoulder)):
                    if 1e3 * geo.dist(A_, B_, skip.get(g))[0] < (SP.HAND_CHOICE_MM if g == 'forearm_rack' and st[k][3] > 1 else SP.RULE_MM[g] + (0.2 if g == 'wrist_links' else 0.5)):
                        v = False; why[k, g] = why.get((k, g), 0) + 1; break
                if v and k == K - 1 and not half and SP.sole_split(geo) < SP.END_SOLE_MM:
                    v = False; why[k, 'soles'] = why.get((k, 'soles'), 0) + 1
            seen[key] = v
        return seen[key]
    for w in range(ways):
        for it in range(budget):
            c = np.zeros(1); back = []
            for k in range(1, K):
                j, e_ = nb[k]; x = c[j] + e_; i = x.argmin(1); back.append(j[np.arange(len(j)), i]); c = x[np.arange(len(j)), i] + shut[k]
            m = int(c.argmin())
            if not np.isfinite(c[m]):
                say('    no chain left after %d rounds; refused postures by station and rule: %s' % (it, why)); return
            P = [m]
            for b in back[::-1]:
                P.append(int(b[P[-1]]))
            P = P[::-1]; Q = np.array([X[k][P[k]] for k in range(K)]); bad = 0
            for k in range(K - 1, 0, -1):
                if not allowed(k, Q[k]):
                    shut[k][np.abs(X[k] - Q[k]).max(1) <= 0.05] = np.inf; bad += 1
            if not bad:
                for k in range(1, K):
                    if not allowed(k, (Q[k - 1] + Q[k]) / 2, True):
                        nb[k][1][P[k], nb[k][0][P[k]] == P[k - 1]] = np.inf; bad += 1
            if not bad:
                break
        else:
            say('    stopped after %d rounds; refused postures by station and rule: %s' % (budget, why)); return
        if verbose:
            print('    chain %d: cost %.2f after %d refused, joint travel stage 1 / leg 1 / leg 2: %s' % (w + 1, c[m], it, ' / '.join('%.2f' % np.abs(np.diff(Q[a:b + 1], axis=0)).sum(0).max() for a, b in _spans(st))), flush=True)
        yield Q
        shut[-1][np.abs(X[-1] - Q[-1]).max(1) <= 0.4] = np.inf                  # next: another posture at full depth


def _spans(st):
    w = [x[4] for x in st]; return [(max(w.index(i) - 1, 0), len(w) - 1 - w[::-1].index(i)) for i in sorted(set(w))]


def plan_stage1(geo, q_start, posture, pos, quat, W, keys, way, T=8.0, S=type('Loose', (SP.Settings,), dict(sp_free=4e-3, sr_free=np.radians(1.0))), rounds=10, warm=None, distances=True):
    """Stage 1 along the key poses (free space: 4 mm and 1 deg loose), warm start from a chain way = (time shares, joints) or from an
    earlier stage 1 (warm; its time distribution is kept). Returns dict ok, t, q (10 ms rows), knots."""
    base = SP.rigid(SP.quat_R(quat), pos); Wi = np.linalg.inv(W); p, R, _ = geo.fk(q_start, posture, base); T0 = SP.rigid(R[0], p[0]) @ W; Kn = Kref = None; hist = []; ok = False; fine = SP.FINE; tau = fine; best = (np.inf, None); shifts = 5; hold = ([], [])
    if warm is not None:
        Kn = Kref = (warm['share'], warm['knots']); tau, T, shifts = warm['tau'], warm['T'], 0
    for r in range(rounds):
        n = SP._ceil_knots(T); share = SP.ramp01(np.interp(np.linspace(0, 1, n + 1), tau, fine)); G = keys.poses(share, T0) @ Wi; TP, TR = G[:, :3, 3], G[:, :3, :3]; res = lambda K_: np.stack([np.interp(share, K_[0], K_[1][:, j]) for j in range(8)], 1)
        if Kn is None:
            Q = res(way); Kref = (share, Q)
        else:
            Q = res(Kn); Q = Q + (1 - SP.ramp01(np.clip(share / 0.25, 0, 1)))[:, None] * (q_start - Q[0])
        near = [(int(np.abs(share - u).argmin()), f, c) for u, f, c in hold[0] + hold[1]]; Q, step = SP.solve_knots(geo, q_start, posture, base, TP, TR, np.ones(n + 1, bool), [0, n], S, Q, res(Kref), avoid=near); Kn = (share, Q); new = [(share[k], f, c) for k, f, c in SP.close_pairs(geo, Q, posture, base, W, step=2)] if distances else []; hold = (hold[1], new); t, q, v, a = SP.rows_of(Q, 0, n); need = max(np.abs(v).max() / V_STAGE1, np.sqrt(np.abs(a).max() / SP.A_LIM)); hist.append((round(T, 2), round(float(need), 3), float(step)))
        ok = bool(need ** 2 <= S.accept and step < 0.005)
        if r >= shifts and ok and need > 0.93 or not np.isfinite(need) or T * need > 30:
            break
        if r < shifts:                                                             # time where the joints need it: the local time is scaled by the local need
            best = min(best, (T * need, tau), key=lambda x: x[0]); tau, g = SP.time_shift(tau, t, v, a, V_STAGE1, SP.A_LIM); T = float(np.clip(T * g, 2.0, 25.0))
            if r == shifts - 1:                                                        # the fastest of these rounds
                T, tau = best[0] / np.sqrt(S.use), best[1]
        elif r < rounds - 1:
            T = T * max(need / np.sqrt(S.use), 0.6)
    q = q.copy(); q[0] = q_start; sv = SP.smallest_sv(geo.fk(q, posture, base)[2]); out = dict(ok=ok, t=t, q=q, knots=Kn[1], share=Kn[0], tau=tau, T=float(T), hist=hist, sv_min=float(sv.min()), rule='path solve', pair=None, value=None, limit=None, row=None)
    if ok and sv.min() < SP.SV_MIN:
        out.update(ok=False, rule='smallest_sv', value=float(sv.min()), limit=SP.SV_MIN, row=int(sv.argmin()))
    if out['ok']:
        o = out['checks'] = SP.check_rows(geo, q, posture, pos, quat, W, geo.part_points()); b = next(((k, x['pair'], x['min_mm'], SP.RULE_MM[k], x['row']) for k, x in o.items() if x['breaches']), None)
        if b:
            out.update(ok=False, **dict(zip(('rule', 'pair', 'value', 'limit', 'row'), b)))
    return out


def _judge(geo, s2, posture, pos, quat, W, goals, cad, row0_s, picture_s, still_s):
    """All rules and the launch rule of a stage 2 path: (refusal or None, remainders per leg, smallest remainder). picture_s: longest wait before the
    second image that the flow allows. A path that keeps leg 1 only with a shorter one is no refusal: picture_max_s and note say so, left is negative."""
    bad = SP.nominal_refusal(geo, s2, pos, quat, W, goals, cad)
    if bad is not None:
        return bad, None, None
    s2.update(pelvis_pos=np.array(pos, float), pelvis_quat=np.array(quat, float), posture=dict(posture), goals=goals, W=np.array(W, float), cad=cad, leg=1, settings=s2.get('settings', SP.Settings)); L = s2['launch'] = launch_left(geo, s2, row0_s, picture_s, still_s); left = min(min(x['part'], x['hand']) for x in L.values())
    w = s2['picture_max_s'] = picture_s + L[1]['part'] / DRIFT_LAUNCH; s2['note'] = None if w >= picture_s else 'leg 1 only up to %.2f s' % (np.floor(100 * w) / 100)
    hard = [(L[2]['part'], 2, 'part'), (L[2]['hand'], 2, 'hand'), (L[1]['hand'], 1, 'hand'), (L[1]['part'] + DRIFT_LAUNCH * (picture_s - min(picture_s, PICTURE_MIN_S)), 1, 'part')]; v, leg, what = min(hard)
    if v < 0:
        bad = ('launch rule leg %d' % leg, what, v, 0.0, None)
    return bad, L, left


def adapt(geo, entry, q_start, posture, pos, quat, W, keys, row0_s, picture_s, still_s):
    """ON THE ROBOT: a library entry moved to the measured stand, posture and part pose in the hand; no search over arm postures. All rules and the
    launch rule are checked for the result. Returns dict ok, stage1, stage2, left, times [s] or ok=False with stage and refusal."""
    t0 = time.perf_counter(); q_start = np.asarray(q_start, float)[:8]; s1 = plan_stage1(geo, q_start, posture, pos, quat, W, keys, None, warm=entry['stage1']); t1 = time.perf_counter()
    if not s1['ok']:
        return dict(ok=False, stage=1, refusal=(s1['rule'], s1['pair'], s1['value'], s1['limit'], s1['row']), times=(t1 - t0,))
    base = SP.rigid(SP.quat_R(quat), pos); cad = SP.Cad(geo, posture, W); p, R, _ = geo.fk(s1['q'][-1], posture, base); goals = SP.choose_goals(SP.rigid(R[0], p[0]) @ W, W, cad, row0_s, 1, picture_s + row0_s, still_s); t2 = time.perf_counter()
    s2 = SP.plan(geo, s1['q'][-1], posture, pos, quat, W, cad.part, cad.slot, goals, hold_s=picture_s + row0_s, lean=entry['lean'], warm=entry['stage2']); t3 = time.perf_counter(); bad, L, left = _judge(geo, s2, posture, pos, quat, W, goals, cad, row0_s, picture_s, still_s); times = (t1 - t0, t2 - t1, t3 - t2, time.perf_counter() - t3)
    return dict(ok=bad is None, stage=2, refusal=bad, stage1=s1, stage2=s2, left=left, picture_max_s=s2.get('picture_max_s'), note=s2.get('note'), times=times)


def make_entry(geo, q_start, posture, pos, quat, W, keys, row0_s, picture_s, still_s, grid=SP.LEAN_GRID, ways=4, n=700, verbose=False):
    """One stand: dict ok, stage1, stage2, lean, launch, log; or ok=False with the refusals of all candidates in log."""
    t0 = time.perf_counter(); q_start = np.asarray(q_start, float)[:8]; base = SP.rigid(SP.quat_R(quat), pos); p, R, _ = geo.fk(q_start, posture, base); T0 = SP.rigid(R[0], p[0]) @ W; cad = SP.Cad(geo, posture, W); u = np.linspace(0, 1, 21); P1 = keys.poses(u, T0); goals = SP.choose_goals(P1[-1], W, cad, row0_s, 1, picture_s + row0_s, still_s); log = []
    say = (lambda *a: print(*a, flush=True)) if verbose else (lambda *a: None)
    for lean in grid:
        pr = SP.plan(geo, q_start, posture, pos, quat, W, cad.part, cad.slot, goals, hold_s=picture_s + row0_s, lean=lean, probe=True, start_pose=P1[-1])
        if not pr['ok']:
            log.append((lean, 'targets', pr['rule'], pr['pair'], pr['value'], pr['limit'])); break
        r = pr['rests']; a = np.unique(np.round(np.linspace(0, r[1], 9)).astype(int))[1:]; b = np.unique(np.round(np.linspace(r[1], r[2], 11)).astype(int))[1:]
        st = [(8.0 * x, T, posture, 1.0, 0) for x, T in zip(u, P1)] + [(8.0 + SP.KNOT_S * s, SP.rigid(pr['TR'][s], pr['TP'][s]) @ W, SP.post_at(pr['posture'], s), 3.0, 1 if s <= r[1] else 2) for s in np.r_[a, b]]; found = []; m = 0
        for Q in chains(geo, base, W, st, q_start, n=n, ways=ways, verbose=verbose):
            m += 1; s1 = plan_stage1(geo, q_start, posture, pos, quat, W, keys, (u, Q[:len(u)]))
            if not s1['ok']:
                log.append((lean, 'chain %d stage 1' % m, s1['rule'], s1['pair'], s1['value'], s1['limit'])); say('  lean %.3f chain %d stage 1 refused:' % (lean, m), *log[-1][2:]); continue
            s2 = SP.plan(geo, s1['q'][-1], posture, pos, quat, W, cad.part, cad.slot, goals, hold_s=picture_s + row0_s, lean=lean, way=(np.r_[0, a, b], Q[len(u) - 1:])); bad, L, left = _judge(geo, s2, posture, pos, quat, W, goals, cad, row0_s, picture_s, still_s)
            if bad is not None:
                log.append((lean, 'chain %d stage 2' % m, *bad[:4])); say('  lean %.3f chain %d (stage 1 %.1f s) stage 2 refused:' % (lean, m, s1['t'][-1]), *bad[:4], '| stop %.2f end %.2f' % (s2['t'][s2['stop_row']], s2['t'][-1]) if 'q' in s2 else ''); continue
            say('  lean %.3f chain %d keeps all rules: stage 1 %.2f s, leg 1 %.2f s, leg 2 %.2f s, launch rule left %.2f mm' % (lean, m, s1['t'][-1], L[1]['t_moving'], L[2]['t_moving'], left), s2['note'] or ''); found.append((left, s1, s2))
        if m == 0:
            log.append((lean, 'chains', 'no chain of postures to full depth', None, None, None)); say('  lean %.3f no chain of postures to full depth' % lean)
        if found:
            left, s1, s2 = max(found, key=lambda x: x[0]); return dict(ok=True, stage1=s1, stage2=s2, lean=lean, left=left, picture_max_s=s2['picture_max_s'], note=s2['note'], row0_s=float(row0_s), picture_s=float(picture_s), still_s=float(still_s), log=log, compute_s=time.perf_counter() - t0)
    return dict(ok=False, log=log, compute_s=time.perf_counter() - t0)


def keep(entry, pos, quat):
    """What a library file needs of an entry: warm starts, lean and stand (plain arrays), and the times the entry was judged with."""
    a, b = entry['stage1'], entry['stage2']; return dict(share=a['share'], knots0=a['knots'], tau0=a['tau'], T0=a['T'], knots1=b['knots'][1], knots2=b['knots'][2], tau1=b['tau'][1], tau2=b['tau'][2], T=np.asarray(b['T'], float), lean=entry['lean'], left=entry['left'], row0_s=entry['row0_s'], picture_s=entry['picture_s'], still_s=entry['still_s'], picture_max_s=entry['picture_max_s'], pelvis_pos=np.asarray(pos, float), pelvis_quat=np.asarray(quat, float))


def load(z):
    """Entry for adapt() from the arrays of keep()."""
    return dict(stage1=dict(share=z['share'], knots=z['knots0'], tau=z['tau0'], T=float(z['T0'])), stage2=dict(knots={1: z['knots1'], 2: z['knots2']}, tau={1: z['tau1'], 2: z['tau2']}, T=np.array(z['T'])), lean=float(z['lean']), pelvis_pos=np.array(z['pelvis_pos']), pelvis_quat=np.array(z['pelvis_quat']))
