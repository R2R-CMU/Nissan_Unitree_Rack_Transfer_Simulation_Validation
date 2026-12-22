"""Item 2 (revised by coordinator): escape from the END-OF-REST state (leaned part), wrist as a free body.
Criteria: distance to the part d(s) is non-decreasing over the first 10 mm of travel (tolerance 0.05 mm) and reaches
1, 2 and 3 mm within 10 mm; d(s) >= 0 (no part penetration) until the hand is out of the opening (clearance to destination
rack and kit >= 30 mm); rack and kit not penetrated. Motions: straight translation (200 directions) optionally with a
small rotation about the wrist pivot (x, y, z, +-5 deg over 200 mm). Finger variants: thumb_0, thumb_1, thumb_2 at lower,
POST and upper limits (27), plus index_0, index_1, middle_0, middle_1 at lower and upper limits. Scratch; not committed."""
import json, sys
exec(open('escape_free.py').read().split('def main')[0])
LIMS = {}
for i, a in enumerate(QA[FI]):
    j = [jj for jj in range(M.njnt) if M.jnt_qposadr[jj] == a][0]
    LIMS[i] = (float(M.jnt_range[j][0]), float(M.jnt_range[j][1]))
POST_F = np.array(POST, float)
def finger_q(th0, th1, th2, ix0=None, ix1=None, md0=None, md1=None):
    q = POST_F.copy()
    q[0], q[1], q[2] = th0, th1, th2
    for idx, v in ((3, ix0), (4, ix1), (5, md0), (6, md1)):
        if v is not None: q[idx] = v
    return q
def variants():
    out = []
    names = {0: 'thumb_0', 1: 'thumb_1', 2: 'thumb_2'}
    for c in itertools.product(['lo', 'post', 'hi'], repeat=3):
        vals = [LIMS[i][0] if t == 'lo' else (LIMS[i][1] if t == 'hi' else POST_F[i]) for i, t in zip(range(3), c)]
        out.append((f'thumb[{c[0]},{c[1]},{c[2]}]', finger_q(*vals)))
    for idx, nm in ((3, 'index_0'), (4, 'index_1'), (5, 'middle_0'), (6, 'middle_1')):
        for t in ('lo', 'hi'):
            q = POST_F.copy(); q[idx] = LIMS[idx][0] if t == 'lo' else LIMS[idx][1]
            out.append((f'{nm}_{t}', q))
    return out
import itertools
def motion(base_p, base_m, pW, d, axis, ang_deg, s_mm):
    R = Rot.from_rotvec(np.asarray(axis, float) * np.radians(ang_deg) * (s_mm / 200.0)).as_matrix() if ang_deg else np.eye(3)
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = d * s_mm * 1e-3
    set_hand(T, base_p, base_m, pW)
def probe(base_p, base_m, pW, d, axis, ang, max_mm=200.0, exit_mm=30.0, grow_mm=10.0):
    """Returns dict: d0, reach (mm reached within growth window or None), valid, exit."""
    s = 0.0; d_prev = None; d0 = None; reach = {1: None, 2: None, 3: None}; ok_grow = True; valid = True; exited = False; minpart = 1e9
    while s <= max_mm + 1e-9:
        motion(base_p, base_m, pW, d, axis, ang, s)
        cp, _ = clearance(PART_G, cut=0.02)
        crk, _ = clearance(OBS_RK, cut=0.035)
        dp = cp * 1e3; drk = crk * 1e3
        if d0 is None: d0 = dp
        if s <= grow_mm + 1e-9:
            if d0 is not None and dp < min(d0, 3.0) - 0.05: ok_grow = False
            for th in reach:
                if reach[th] is None and dp >= th: reach[th] = s
        if dp < 0: valid = False
        if drk < 0: valid = False
        minpart = min(minpart, dp)
        if drk >= exit_mm: exited = True; break
        if not valid: break
        d_prev = dp; s += 1.0
    set_hand(np.eye(4), base_p, base_m, pW)
    return dict(d0=round(d0, 3) if d0 is not None else None, grow_ok=ok_grow, reach_mm={k: v for k, v in reach.items()},
                valid=valid, exited=exited, min_part_mm=round(minpart, 3))
def main():
    DIRS = fib_dirs(100)
    RACKT = {k: v['rack_translation_mm'] for k, v in json.load(open('retreat_first.json')).items()}
    out = {}
    VARS = variants()
    for b in (2, 3, 5):
        set_rack_t(np.array(RACKT[str(b)], float) * 1e-3)
        mj.mj_setState(M, D, np.load(f'end_rest_b{b}.npy'), SPEC); mj.mj_forward(M, D)
        out[str(b)] = dict(variants={})
        scored = []
        for name, qf in VARS:
            D.qpos[QA[FI]] = qf; mj.mj_kinematics(M, D)
            bp, bm, pW = hand_base()
            d0, _ = clearance(PART_G, cut=0.02); d0 = d0 * 1e3
            good = {1: 0, 2: 0, 3: 0}
            for d in DIRS:
                r = probe(bp, bm, pW, d, [0, 0, 1], 0.0, max_mm=10.0, exit_mm=1e9, grow_mm=10.0)
                if r['grow_ok'] and r['valid']:
                    for th in (1, 2, 3):
                        if r['reach_mm'][th] is not None: good[th] += 1
            out[str(b)]['variants'][name] = dict(start_part_mm=round(d0, 3), dirs_reaching_1_2_3mm_in_10mm=good)
            scored.append((good[3], good[2], good[1], d0, name))
            print(b, name, round(d0, 3), good, flush=True)
        scored.sort(reverse=True)
        top = [s[4] for s in scored[:3]]
        out[str(b)]['top_variants'] = top
        qmap = dict(VARS)
        full = {}
        for name in top:
            D.qpos[QA[FI]] = qmap[name]; mj.mj_kinematics(M, D)
            bp, bm, pW = hand_base()
            paths = []
            for d in DIRS:
                for axis, ang in [([0, 0, 1], 0.0)] + [(ax, a) for ax in ([1, 0, 0], [0, 1, 0], [0, 0, 1]) for a in (5.0, -5.0)]:
                    r = probe(bp, bm, pW, d, axis, ang)
                    if r['valid'] and r['exited'] and r['grow_ok'] and r['reach_mm'][3] is not None:
                        paths.append((r['min_part_mm'], r['reach_mm'][3], [round(float(x), 3) for x in d], axis, ang))
            paths.sort(key=lambda p: -p[0])
            full[name] = dict(n_full_paths=len(paths), best=paths[:3] if paths else None)
            print(b, 'FULL', name, len(paths), (paths[0] if paths else None), flush=True)
        out[str(b)]['full'] = full
        json.dump(out, open('escape2.json', 'w'), indent=1, default=str)
    print('done', flush=True)
if __name__ == '__main__':
    main()
