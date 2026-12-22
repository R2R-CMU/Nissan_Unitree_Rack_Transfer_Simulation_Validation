"""Escape search, corrected criteria (after the reviewer report): growth floor min(d0, 3 mm) - 0.05 over 10 mm and 3 mm reached
within 10 mm; growth tested with rotations 0 and +-5 deg about the wrist axes; 200 directions; finger sweep from the posture
POST (fallen part, end-of-rest pose) or from the grip command (held part, pre-opening pose) to each posture, hand fixed, checked
for part and rack/kit penetration. Full paths only over growth-valid (direction, rotation) pairs. Scratch; not committed."""
import json, itertools
exec(open('escape2.py').read().split('\ndef main():')[0])
ROT = [([0, 0, 1], 0.0)] + [(ax, a) for ax in ([1, 0, 0], [0, 1, 0], [0, 0, 1]) for a in (5.0, -5.0)]
def sweep_min(q_from, q_to, n=20):
    mn = 1e9; mr = 1e9
    for k in range(1, n + 1):
        q = q_from + (q_to - q_from) * k / n
        D.qpos[QA[FI]] = q; mj.mj_kinematics(M, D)
        cp = clearance(PART_G, cut=0.02)[0] * 1e3; cr = clearance(OBS_RK, cut=0.035)[0] * 1e3
        mn = min(mn, cp); mr = min(mr, cr)
    return round(mn, 3), round(mr, 3)
def variants4():
    out = []
    for t0, t1, t2 in itertools.product([('lo', LIMS[0][0]), ('post-0.25', POST_F[0] - 0.25), ('post', POST_F[0])],
                                       [('lo', LIMS[1][0]), ('post', POST_F[1])], [('lo', LIMS[2][0]), ('post', POST_F[2])]):
        q = finger_q(np.clip(t0[1], *LIMS[0]), np.clip(t1[1], *LIMS[1]), np.clip(t2[1], *LIMS[2]))
        out.append((f'thumb0[{t0[0]}] thumb1[{t1[0]}] thumb2[{t2[0]}]', q))
    return out
def main4(bs=(2, 3, 5)):
    DIRS = fib_dirs(200)
    RACKT = {k: v['rack_translation_mm'] for k, v in json.load(open('retreat_first.json')).items()}
    out = {}
    REL = np.load('drop_scn2_state.npy')
    for b in bs:
        set_rack_t(np.array(RACKT[str(b)], float) * 1e-3)
        # pre-opening (held) pose: REL state with the registered hold at the IK target, fixed rack
        mj.mj_setState(M, D, REL, SPEC); mj.mj_forward(M, D)
        for s in range(1000): ctrl(D, TGT.copy(), LAST_CMD[FI], LAST_FF[FI])
        st_pre = np.zeros(mj.mj_stateSize(M, SPEC)); mj.mj_getState(M, D, st_pre, SPEC)
        held_q = D.qpos[QA[FI]].copy()
        out[str(b)] = {}
        for name, qf in variants4():
            rec = {}
            mj.mj_setState(M, D, st_pre, SPEC); mj.mj_forward(M, D)
            rec['sweep_held_grip_to_posture_min_part_mm_rack_mm'] = sweep_min(held_q, qf)
            mj.mj_setState(M, D, np.load(f'end_rest_b{b}.npy'), SPEC); mj.mj_forward(M, D)
            rec['sweep_fallen_post_to_posture_min_part_mm_rack_mm'] = sweep_min(POST_F.copy(), qf)
            D.qpos[QA[FI]] = qf; mj.mj_kinematics(M, D)
            bp, bm, pW = hand_base()
            rec['start_part_mm'] = round(clearance(PART_G, cut=0.02)[0] * 1e3, 3)
            grow = []
            for k, d in enumerate(DIRS):
                for ri, (axis, ang) in enumerate(ROT):
                    r = probe(bp, bm, pW, d, axis, ang, max_mm=10.0, exit_mm=1e9, grow_mm=10.0)
                    if r['grow_ok'] and r['valid'] and r['reach_mm'][3] is not None: grow.append((k, ri))
            rec['growth_pairs'] = len(grow)
            full = []
            for k, ri in grow:
                axis, ang = ROT[ri]
                r = probe(bp, bm, pW, DIRS[k], axis, ang)
                if r['valid'] and r['exited'] and r['grow_ok'] and r['reach_mm'][3] is not None:
                    full.append((r['min_part_mm'], [round(float(x), 3) for x in DIRS[k]], axis, ang))
            full.sort(key=lambda p: -p[0])
            rec['full_paths'] = len(full); rec['best'] = full[0] if full else None
            out[str(b)][name] = rec
            print(b, name, rec, flush=True)
            json.dump(out, open('escape4.json', 'w'), indent=1, default=str)
    print('done', flush=True)
if __name__ == '__main__':
    import sys
    main4(tuple(int(x) for x in sys.argv[1:]) or (2, 3, 5))
