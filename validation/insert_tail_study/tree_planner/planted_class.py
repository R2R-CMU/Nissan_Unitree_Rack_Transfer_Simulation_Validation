"""Per-class planted check, isolated from the checker's first-failure logic.
For each class pair (ka|kb): (a) count the geom pairs of the class, (b) place the bodies into overlap directly (rack body
shifted in world; arm joints scanned at the base state; or part moved), (c) compare the class minimum from the checker's
pair list (prefilter + mj_geomDistance on the class geoms) with an independent minimum over all collision geoms of the
same bodies (no prefilter, no class lists). Control: wrist vs rack at the last entry row must be 12.8 mm (verify2).
usage: planted_class.py JOINED.npz"""
import os, sys, json, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
z = np.load(ARGV[1]); P = z['path']; base = np.array(z['base'], float)
chk = Checker(base, -0.20); chk.finger = None; chk.frozen_pose = None; chk.part_offset = None; chk.hand_part_check = False
LAST = len(P) - 1     # entry route: last row is REL 83
G = lambda c: np.array([g for g in range(M2.ngeom) if CLS[g] == c], int)
def class_min_list(ka, kb):
    A, B = G(ka), G(kb)
    cen, rb = D2.geom_xpos, M2.geom_rbound
    best = (9e9, '')
    npairs = 0
    for a in A:
        for b in B:
            if a == b: continue
            dc = np.linalg.norm(cen[a] - cen[b]) - rb[a] - rb[b]
            if dc < 0.2:
                npairs += 1
                d = mj.mj_geomDistance(M2, D2, int(a), int(b), 0.2, FROMTO)
                if d < best[0]:
                    best = (d, '%s|%s' % (M2.body(M2.geom_bodyid[a]).name, M2.body(M2.geom_bodyid[b]).name))
    return best, npairs
def independent_min(ka, kb):
    ba = {M2.geom_bodyid[g] for g in G(ka)}; bb = {M2.geom_bodyid[g] for g in G(kb)}
    ga = [g for g in range(M2.ngeom) if M2.geom_bodyid[g] in ba and (M2.geom_contype[g] or M2.geom_conaffinity[g])]
    gb = [g for g in range(M2.ngeom) if M2.geom_bodyid[g] in bb and (M2.geom_contype[g] or M2.geom_conaffinity[g])]
    cen, rb = D2.geom_xpos, M2.geom_rbound
    best = 9e9
    for a in ga:
        for b in gb:
            if a == b or M2.geom_bodyid[a] == M2.geom_bodyid[b]: continue
            d = mj.mj_geomDistance(M2, D2, int(a), int(b), 0.2, FROMTO)
            best = min(best, d)
    return best
chk.set_state(P[LAST])
RACK = M2.body('target_cart').id
CLASSES = [('rack', 'wrist'), ('rack', 'wristyaw'), ('rack', 'elbow'), ('rack', 'rsh'), ('body', 'wrist'), ('body', 'hand'), ('body', 'wristyaw'),
           ('rack', 'hand'), ('body', 'rsh'), ('body', 'elbow'), ('part', 'rack'), ('part', 'body'), ('part', 'hand')]
out = {}
def overlap_rack(kx):
    """shift the rack body (world child, independent of the arm) toward the class X geoms until the class min is negative"""
    chk.set_state(P[LAST])
    cX = D2.geom_xpos[G(kx)].mean(axis=0); cR = D2.geom_xpos[G('rack')].mean(axis=0)
    d = (cX - cR) / np.linalg.norm(cX - cR)
    orig = M2.body_pos[RACK].copy(); found = None
    for s in np.arange(0.0, 0.40, 0.001):
        M2.body_pos[RACK] = orig + d * s
        mj.mj_kinematics(M2, D2)
        (m, pair), n = class_min_list('rack', kx)
        if m < 0:
            ind = independent_min('rack', kx)
            found = dict(shift_mm=round(s * 1e3, 1), checker_min_mm=round(m * 1e3, 3), independent_min_mm=round(ind * 1e3, 3), pair=pair)
            break
    M2.body_pos[RACK] = orig; mj.mj_kinematics(M2, D2)
    return found
def overlap_arm(kx, kb):
    """scan arm joints (planner state) at the base state until the class min (kx vs kb) is negative"""
    for j in range(7):
        for dd in np.r_[np.arange(0.01, 1.6, 0.01), -np.arange(0.01, 1.6, 0.01)]:
            q = P[LAST].copy(); q[j] += dd
            chk.set_state(q)
            (m, pair), n = class_min_list(kx, kb)
            if m < 0:
                ind = independent_min(kx, kb)
                return dict(joint=j, offset=round(float(dd), 3), checker_min_mm=round(m * 1e3, 3), independent_min_mm=round(ind * 1e3, 3), pair=pair)
    return None
def overlap_random(kx, kb, n=3000, seed=0):
    rng = np.random.default_rng(seed)
    base_q = P[LAST].copy()
    for it in range(n):
        q = base_q.copy(); q[:7] += rng.uniform(-1.2, 1.2, 7)
        q[:7] = np.clip(q[:7], pl.arm.ranges[0] + JM, pl.arm.ranges[1] - JM)
        chk.set_state(q)
        (m, pair), nn = class_min_list(kx, kb)
        if m < 0:
            ind = independent_min(kx, kb)
            return dict(random_iter=it, checker_min_mm=round(m * 1e3, 3), independent_min_mm=round(ind * 1e3, 3), pair=pair,
                        q_arm=np.round(q[:7], 3).tolist())
    return None
def overlap_part(kx, idx=None):
    idx = LAST if idx is None else idx
    chk.set_state(P[idx]); qi = D2.qpos[PART_ADR:PART_ADR + 3].copy()
    for dvec in ([1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]):
        for s in np.arange(0.0, 0.32, 0.002):
            D2.qpos[PART_ADR:PART_ADR + 3] = qi + np.array(dvec, float) * s; mj.mj_kinematics(M2, D2)
            (m, pair), n = class_min_list('part', kx)
            if m < 0:
                ind = independent_min('part', kx)
                D2.qpos[PART_ADR:PART_ADR + 3] = qi; mj.mj_kinematics(M2, D2)
                return dict(dir=dvec, shift_mm=round(s * 1e3, 1), checker_min_mm=round(m * 1e3, 3), independent_min_mm=round(ind * 1e3, 3), pair=pair)
    D2.qpos[PART_ADR:PART_ADR + 3] = qi; mj.mj_kinematics(M2, D2)
    return None
# control: wrist vs rack at the base state
chk.set_state(P[LAST])
(m, pair), n = class_min_list('rack', 'wrist'); ind = independent_min('rack', 'wrist')
out['control_wrist_rack_mm'] = dict(checker=round(m * 1e3, 3), independent=round(ind * 1e3, 3), pair=pair, pairs=n, expect=12.8)
if __name__ == '__main__':
    for ka, kb in CLASSES:
        chk.set_state(P[LAST])
        (m0, pair0), n0 = class_min_list(ka, kb); ind0 = independent_min(ka, kb)
        rec = dict(pairs=int(np.sum([1 for a in G(ka) for b in G(kb) if a != b])), prefiltered_pairs=n0, base_min_mm=round(m0 * 1e3, 2), base_pair=pair0, independent_base_mm=round(ind0 * 1e3, 2))
        if ka == 'rack':
            rec['planted'] = overlap_rack(kb) or overlap_arm(kb, 'rack') or overlap_random(kb, 'rack')
        elif ka == 'part':
            rec['planted'] = overlap_part(kb, 0 if kb == 'body' else None)
        else:
            rec['planted'] = overlap_arm(kb, ka) or overlap_random(kb, ka)
        rec['ok'] = bool(rec['pairs'] > 0 and rec['planted'] is not None and abs(rec['planted']['checker_min_mm'] - rec['planted']['independent_min_mm']) <= 0.1)
        out[ka + '|' + kb] = rec
        print(ka, kb, json.dumps(rec, default=str), flush=True)
    json.dump(out, open('planted_class.json', 'w'), indent=1, default=str)
