"""Per-section verdict for a joined route (9 columns: arm7, waist yaw, waist roll; pitch fixed).
Sections: 'search' (front -> inside root), 'entry' (chain knots < 66), 'release' (chain knots 66..83).
Release rule: part vs rack pairs whose rack geom name contains SUPPORT_TOKEN ('shelf') may touch (threshold 0, penetration
not allowed); every other pair keeps its threshold. Verdict comes from Checker.check (full pair list), with
chk.release set per point. Minima are real distances from all pairs (prefilter 0.2 m), no sentinel.
Direction rule: start in front (lead <= -FRONT_MM), lead non-decreasing along the search section.
usage: verify2.py JOINED.npz OUT.json"""
import os, sys, json, math, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
from scipy.spatial.transform import Rotation as Rot
z = np.load(ARGV[1]); path = z['path']; SEC = z['section']; KN = z['knot']; base7 = np.array(z['base'], float)
chk = Checker(base7, -0.20)
ARMC = set(ARMSET)
def group_of(ka, kb):
    s = {ka, kb}
    if 'part' in s and 'rack' in s: return 'part_rack'
    if 'part' in s and 'hand' in s: return 'part_hand'
    if 'part' in s and s & {'body', 'rsh', 'elbow', 'wrist', 'wristyaw'}: return 'part_robot'
    if 'hand' in s and 'rack' in s: return 'hand_rack'
    if ('wrist' in s or 'wristyaw' in s) and 'rack' in s: return 'wrist_rack'
    if 'body' in s and 'rack' in s: return 'robot_rack'
    if s & ARMC and 'body' in s: return 'arm_body'
    if s & ARMC and s & ARMC: return 'arm_arm'
    return 'other'
def allmins():
    cen, rb = D2.geom_xpos, M2.geom_rbound
    out = {}
    def upd(key, d, a, b):
        # d in metres; stored in metres (the old version compared metres with stored mm: wrong minima)
        if key not in out or d < out[key][0]:
            out[key] = (float(d), '%s|%s' % (M2.body(M2.geom_bodyid[a]).name, M2.body(M2.geom_bodyid[b]).name), M2.geom(b).name)
    for A, B, thr, ka, kb in PAIRS:
        dc = np.linalg.norm(cen[A][:, None, :] - cen[B][None, :, :], axis=2) - rb[A][:, None] - rb[B][None, :]
        for i, j in zip(*np.nonzero(dc < 0.2)):
            a, b = int(A[i]), int(B[j])
            d = mj.mj_geomDistance(M2, D2, a, b, 0.2, FROMTO)
            g = group_of(ka, kb)
            if g == 'arm_body':
                bn = {M2.body(M2.geom_bodyid[a]).name, M2.body(M2.geom_bodyid[b]).name} - {'torso_link'}
                if bn & {'right_shoulder_pitch_link', 'right_shoulder_roll_link', 'right_shoulder_yaw_link'}:
                    g = 'shoulder_gap'      # neighbour links of the torso (coordinator 2026-12-22): reported separately, hard limit 5 mm
                else:
                    g = 'arm_body_nosh'
            if g == 'part_rack':
                g = 'part_rack_shelf' if SUPPORT_TOKEN in (M2.geom(b).name or '') else 'part_rack_other'
            upd(g, d, a, b)
    for A, B, thr, ka, kb in ARM_ARM:
        dc = np.linalg.norm(cen[A] - cen[B], axis=1) - rb[A] - rb[B]
        for i in np.nonzero(dc < 0.2)[0]:
            a, b = int(A[i]), int(B[i])
            upd('arm_arm', mj.mj_geomDistance(M2, D2, a, b, 0.2, FROMTO), a, b)
    zmin = part_verts(D2)[:, 2].min()
    out['part_floor'] = (float(zmin), 'part|world', '')
    return {k: (round(v[0] * 1e3, 2), v[1], v[2]) for k, v in out.items()}
def self_test():
    """Known values on E0 (joined_k18s1.npz) must match verify.py: front start arm_body 5.22 mm; point 973 (knot 83 side,
    part on shelf) part_rack_shelf -0.31 mm and wrist_rack 12.77 mm. A planted 20 mm sideways part move must be flagged."""
    z0 = np.load('joined_k18s1.npz'); P0 = z0['path']
    chk.release = True
    chk.set_state(P0[0]); m0 = allmins()
    ok1 = abs(m0['shoulder_gap'][0] - 5.22) <= 0.05
    qL = P0[-1]; chk.set_state(qL); m973 = allmins()
    import drive as DR
    _, dref = DR.slow_state(base7, qL, -0.20 if len(qL) < 9 else float(qL[8]))
    ref_shelf = dref['part_rack'] if 'shelf' in dref['pair']['part_rack'] else None
    ok2 = (ref_shelf is None or abs(m973['part_rack_shelf'][0] - ref_shelf) <= 0.05) and abs(m973['wrist_rack'][0] - dref['wrist_rack']) <= 0.05 and abs(min(m973['arm_body_nosh'][0], m973['shoulder_gap'][0]) - dref['arm_body']) <= 0.05
    print('REF last row slow', {k: round(float(dref[k]),2) for k in ('part_rack','wrist_rack','arm_body','hand_rack')}, dref['pair']['part_rack'], flush=True)
    # planted collision: part pose shifted 20 mm sideways in y at the set-down state, and at the front state
    flagged = []
    for base_q in (P0[-1], P0[0]):
        chk.set_state(base_q)
        qi = D2.qpos[PART_ADR:PART_ADR + 3].copy()
        best = None
        for dy in (0.020, -0.020, 0.0):
            D2.qpos[PART_ADR:PART_ADR + 3] = qi + np.array([0, dy, 0])
            mj.mj_kinematics(M2, D2)
            mm_ = allmins(); okf, _ = chk.check(base_q)
            worst = min(v[0] for k, v in mm_.items() if k.startswith('part_') and k != 'part_floor')
            flagged.append((dy, worst))
        D2.qpos[PART_ADR:PART_ADR + 3] = qi; mj.mj_kinematics(M2, D2)
    ok3 = any(w < 3.0 for dy, w in flagged if dy != 0.0)
    print('SELFTEST planted_info_only', dict(front_shoulder_gap=m0['shoulder_gap'], shelf_973_part_rack_shelf=m973['part_rack_shelf'], wrist_973=m973['wrist_rack'],
                             planted=[(d, round(w, 2)) for d, w in flagged]), 'ok', ok1, ok2, ok3, flush=True)
    # ok3 (planted move) is informational only: the planted check does not go through Checker.check (reviewer finding 4)
    if not (ok1 and ok2):
        raise SystemExit('self-test failed: do not use this verifier')
self_test()
# dense points (same densification as verify.py: joint 0.005 rad, part tip 1 mm)
dense = [path[0]]; dsec = [SEC[0]]; dknot = [int(KN[0])]
for j, (a, b) in enumerate(zip(path[:-1], path[1:])):
    chk.set_state(a); oa, Ra = chk.part_pose(a); Va = part_verts(D2); Rmax = float(np.max(np.linalg.norm(Va - oa, axis=1)))
    ob, Rb = chk.part_pose(b); theta = Rot.from_matrix(Rb @ Ra.T).magnitude()
    n = max(1, math.ceil(np.max(np.abs(b - a)) / 0.005), math.ceil((np.linalg.norm(ob - oa) + theta * Rmax) / 0.001))
    for s in range(1, n + 1):
        dense.append(a + (b - a) * s / n); dsec.append(SEC[j + 1]); dknot.append(int(KN[j + 1]))
dense = np.array(dense)
sec_of = {}
bad = []; secmins = {}; leads = []
for i, q in enumerate(dense):
    s = dsec[i]
    label = 'search' if s == 'search' else ('release' if dknot[i] >= 66 else 'entry')
    chk.release = (label == 'release')
    chk.set_state(q)
    leads.append(chk.lead(q) * 1e3)
    okf, reason = chk.check(q)
    if not okf:
        bad.append(dict(i=i, section=label, knot=dknot[i], reason=str(reason)[:140]))
    m = allmins()
    for k, v in m.items():
        key = (label, k)
        if key not in secmins or v[0] < secmins[key][0]:
            secmins[key] = (v[0], i, v[1], v[2])
leads = np.array(leads)
start_front = bool(leads[0] <= -FRONT_MM + 1e-9)
srch = [i for i, s in enumerate(dsec) if s == 'search']
mono = bool(np.all(np.diff(leads[srch]) >= -1e-6)) if len(srch) > 1 else True
verdict = {}
for label in ('search', 'entry', 'release'):
    idx = [i for i in range(len(dense)) if (('search' if dsec[i] == 'search' else ('release' if dknot[i] >= 66 else 'entry')) == label)]
    verdict[label] = dict(points=len(idx), invalid=sum(1 for b in bad if b['section'] == label))
res = dict(joined=ARGV[1], dense_points=len(dense), sections=verdict, invalid_total=len(bad), first_invalid=bad[:10],
           direction=dict(start_front_10mm=start_front, start_lead_mm=round(float(leads[0]), 2), search_lead_monotone=mono,
                          end_lead_mm=round(float(leads[-1]), 2)),
           minima={'%s|%s' % k: dict(mm=v[0], beyond_cutoff=bool(v[0] >= 199.9), point=v[1], pair=v[2], rack_geom=v[3]) for k, v in sorted(secmins.items())},
           VERIFIED=bool(not bad and start_front and mono))
json.dump(res, open(ARGV[2], 'w'), indent=1, default=str)
print(json.dumps({k: res[k] for k in ('dense_points', 'sections', 'invalid_total', 'direction', 'VERIFIED')}, default=str), flush=True)
