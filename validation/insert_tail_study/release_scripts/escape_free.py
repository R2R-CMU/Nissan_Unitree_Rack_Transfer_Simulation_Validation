"""Item 2 (geometric): free escape path for the opened hand from the END-OF-REST state (leaned part).
Wrist as a free body: a rigid translation of all hand/wrist geoms about the wrist pivot (fingers fixed, or varied).
Obstacles: our part at rest (PART), destination rack (target*), kit geoms (source* bodies and the other kit parts).
Per straight path: clearance to the part along the path until the hand is out of the opening (clearance to rack and kit
>= 30 mm); rack and kit must not be penetrated along the way. Scratch; not committed."""
import json, sys
exec(open('drop_scn3.py').read().split('results = {}')[0])
cm = (M.geom_contype | M.geom_conaffinity) != 0
def body_of(g): return M.body(M.geom_bodyid[g]).name
HAND_G = np.array([g for g in HANDG if body_of(g) != 'right_elbow_link'])
PARTSET = set(PARTG)
PART_G = np.array(sorted(g for g in PARTG if cm[g]))
RACK_G = np.array([g for g in range(M.ngeom) if (M.geom(g).name or '').startswith('target') and cm[g]])
HANDSET = set(int(g) for g in HAND_G)
KIT_G = np.array([g for g in range(M.ngeom) if cm[g] and g not in PARTSET and g not in HANDSET and not (M.geom(g).name or '').startswith('target')
                  and (body_of(g).startswith('source') or body_of(g).startswith('part_S'))])
OBS_RK = np.r_[RACK_G, KIT_G]
RB = M.geom_rbound
fromto = np.zeros(6)
FNAMES = ['thumb_0', 'thumb_1', 'thumb_2', 'index_0', 'index_1', 'middle_0', 'middle_1']
def fib_dirs(n):
    i = np.arange(n) + 0.5; phi = np.arccos(1 - 2 * i / n); th = np.pi * (1 + 5 ** 0.5) * i
    return np.c_[np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)]
def clearance(obs, cut=0.06):
    hc = D.geom_xpos[HAND_G]; oc = D.geom_xpos[obs]
    gap = np.linalg.norm(hc[:, None] - oc[None], axis=-1) - RB[HAND_G][:, None] - RB[obs][None]
    hi, oi = np.where(gap < cut)
    best = 1e9; pair = None
    for a, b_ in zip(hi, oi):
        dd = mj.mj_geomDistance(M, D, int(HAND_G[a]), int(obs[b_]), 0.2, fromto)
        if dd < best: best = dd; pair = (body_of(int(HAND_G[a])), body_of(int(obs[b_])), M.geom(int(obs[b_])).name or '')
    return best, pair
def hand_base():
    mj.mj_kinematics(M, D)
    return D.geom_xpos[HAND_G].copy(), D.geom_xmat[HAND_G].reshape(-1, 3, 3).copy(), wrist_T(D)[:3, 3].copy()
def set_hand(T, base_pos, base_mat, pW):
    R = T[:3, :3]; t = T[:3, 3]
    D.geom_xpos[HAND_G] = (base_pos - pW) @ R.T + pW + t
    D.geom_xmat[HAND_G] = np.einsum('ij,njk->nik', R, base_mat).reshape(-1, 9)
def path_profile(base_pos, base_mat, pW, d, steps_mm=2.0, max_mm=200.0, exit_mm=30.0):
    minp = 1e9; minrk = 1e9; pair_min = None; exit_at = None; s = 0.0
    while s <= max_mm + 1e-9:
        T = np.eye(4); T[:3, 3] = d * s * 1e-3
        set_hand(T, base_pos, base_mat, pW)
        cp, pr = clearance(PART_G)
        crk, _ = clearance(OBS_RK, cut=0.035)
        if cp * 1e3 < minp: minp = cp * 1e3; pair_min = pr
        minrk = min(minrk, crk * 1e3)
        if crk * 1e3 < 0.0: break
        if crk * 1e3 >= exit_mm: exit_at = s; break
        s += steps_mm
    set_hand(np.eye(4), base_pos, base_mat, pW)
    return minp, minrk, exit_at, pair_min
RACKT = json.load(open('retreat_first.json'))
RACKT = {k: v['rack_translation_mm'] for k, v in RACKT.items()}
def main():
    DIRS = fib_dirs(200)
    POST_F = np.array(POST, float)
    lims = {}
    for i, a in enumerate(QA[FI]):
        j = [jj for jj in range(M.njnt) if M.jnt_qposadr[jj] == a][0]
        lims[i] = (float(M.jnt_range[j][0]), float(M.jnt_range[j][1]))
    variants = [('POST', POST_F.copy())]
    for i in range(7):
        for dlt in (-0.25, 0.25):
            v = POST_F.copy(); v[i] = np.clip(v[i] + dlt, lims[i][0], lims[i][1])
            variants.append((f'{FNAMES[i]}{dlt:+.2f}', v))
    out = {}
    for b in (2, 3, 5):
        set_rack_t(np.array(RACKT[str(b)], float) * 1e-3)
        mj.mj_setState(M, D, np.load(f'end_rest_b{b}.npy'), SPEC); mj.mj_forward(M, D)
        out[str(b)] = {}
        for name, qf in variants:
            D.qpos[QA[FI]] = qf; mj.mj_kinematics(M, D)
            bp, bm, pW = hand_base()
            start_p, _ = clearance(PART_G)
            res = []
            for k, d in enumerate(DIRS):
                minp, minrk, ex, pr = path_profile(bp, bm, pW, d)
                if ex is not None and minrk >= 0.0:
                    res.append((minp, k, ex, pr))
            res.sort(key=lambda r: -r[0])
            best = res[0] if res else None
            out[str(b)][name] = dict(start_part_clearance_mm=round(start_p * 1e3, 3), n_valid_dirs=len(res),
                                     best_min_part_clearance_mm=(round(best[0], 3) if best else None),
                                     best_dir=(DIRS[best[1]].round(3).tolist() if best else None),
                                     best_exit_mm=(best[2] if best else None), pair_at_min=(best[3] if best else None))
            print(b, name, out[str(b)][name], flush=True)
    json.dump(out, open('escape_free.json', 'w'), indent=1, default=str)
    print('done', flush=True)
if __name__ == '__main__':
    main()
