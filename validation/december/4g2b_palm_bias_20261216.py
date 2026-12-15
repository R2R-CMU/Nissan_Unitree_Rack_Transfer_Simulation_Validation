"""Amendment 4g2b (dev, simulation only): why the palm registration is biased at exact X, and a reduced-bias variant.

Builds on the 4g2 feasibility study (4g2_study_20261215.py, reused unchanged for scene, CAD and constants).
Stages (each in its own wrist root and fragment directory under STORE):
  diag    decomposition ladder at exact X on dev frame seeds (m2m baseline vs one factor at a time)
  fresh   reduced-bias variant at exact X on fresh frame seeds, then natural calibrations on draws 8201-8208
  inject  reduced-bias variant on X_hat = X_true perturbed by 3 and 5 mm (power sweep, not a threshold)
  summary merge the fragments into validation/december/4g2b_palm_bias_20261216.json (statistics only)

Evaluator-only quantities (X_true, the segmentation palm label, beta of X_hat against truth) are used only for
reporting. The statistics used by the check (depth, encoder FK, palm CAD, X_hat) never read them.

Variants. m2m is the 4g2 statistic (inhand._icp, model-to-data correspondences). v2 is the proposed change:
  (1) data-to-model correspondences, point-to-plane, same gate schedule (removes a shared translation bias
      that the noisy depth induces in model-to-data matching);
  (2) a 30 degree normal-consistency gate on matches, from normals computed on the depth grid (drops environment
      surfaces that enter the palm band);
  (3) a frame is refused when fewer than 1500 matches survive (a palm view that small captures to a wrong minimum).
The check still takes the mean of the accepted frames. No threshold is registered here.

Usage: python -B validation/december/4g2b_palm_bias_20261216.py STAGE   (env as in the study plan)
"""
import argparse, json, importlib.util
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from trimstack.job import STORE
from trimstack.inhand_study import build_wrist_root
from trimstack import inhand as ih
from trimstack import inhand_calibration as ic
from trimstack import handeye as he
from trimstack import handeye_sim as hs

_HERE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location('g2study', _HERE / '4g2_study_20261215.py')
g2 = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(g2)

N_FRAMES = 12
DIAG_SEEDS = [20261215, 20261216]          # dev frame seeds already used in the ladder (tuning seeds)
FRESH_SEEDS = [20261217, 20261218, 20261219]   # fresh frame seeds for the exact-X residual
CHECK_SEED = 20261220                      # frame seed for the calibration and injection checks
CAL_DRAWS = list(range(8201, 8209))
INJECT_MM = [3., 5.]
INJECT_DIRS = 3
MIN_MATCH = 1500
NORMAL_DEG = 30.
M2M = dict(mode='m2m', minmatch=0)
V2 = dict(mode='d2m', normal_deg=NORMAL_DEG, minmatch=MIN_MATCH)
D2M = dict(mode='d2m', normal_deg=None, minmatch=0)


def beta_mm(G):
    return float(1000 * (np.linalg.norm(G[:3, 3]) + g2.L_M * np.linalg.norm(Rotation.from_matrix(G[:3, :3]).as_rotvec())))


def vec6(G):
    return np.r_[1000 * G[:3, 3], 1000 * g2.L_M * Rotation.from_matrix(G[:3, :3]).as_rotvec()]


def frames(sc, q, rng, noise=True, drop=True, stride=2):
    """Camera-frame points from one depth frame, the palm label (evaluator only) and depth-grid normals (camera frame)."""
    sc.set_q(q)
    sc.r.update_scene(sc.d, camera='wrist_cam')
    sc.r.enable_depth_rendering(); depth = sc.r.render().copy(); sc.r.disable_depth_rendering()
    sc.r.enable_segmentation_rendering(); seg = sc.r.render()[..., 0].copy(); sc.r.disable_segmentation_rendering()
    if noise:
        depth = depth + rng.normal(0, g2.DEPTH_SIGMA, depth.shape).astype(np.float32)
    if drop:
        depth[rng.random(depth.shape) < g2.DROP] = 0.
    h, w = depth.shape
    vg, ug = np.mgrid[0:h:stride, 0:w:stride]
    D = depth[vg, ug].astype(float)
    valid = np.isfinite(D) & (D > .06) & (D < 2.5)
    K = sc.K
    Dv = np.where(valid, D, np.nan)
    Pg = np.dstack([(ug - K[0, 2]) * Dv / K[0, 0], (vg - K[1, 2]) * Dv / K[1, 1], Dv])
    dU = np.full_like(Pg, np.nan); dV = np.full_like(Pg, np.nan)
    dU[:, 1:-1] = Pg[:, 2:] - Pg[:, :-2]
    dV[1:-1, :] = Pg[2:, :] - Pg[:-2, :]
    with np.errstate(invalid='ignore', divide='ignore'):
        Ng = np.cross(dU, dV); Ng = Ng / np.linalg.norm(Ng, axis=2, keepdims=True)
        sg = np.sign(np.einsum('ijk,ijk->ij', Ng, Pg))
        Ng = Ng * (-sg)[..., None]                 # face the camera
    P = Pg[valid]
    lab = seg[vg, ug][valid] == sc.g
    normals = Ng[valid]
    q_enc = q + rng.normal(0, 2e-4, q.shape)     # encoder reading for the occluder FK
    sc.set_q(q_enc)
    occ = sc.other_links_wrist()
    return P, occ, lab, normals


def icp_d2m(sc, Pk, Nk, c, iters, thr, normal_deg):
    """Data-to-model point-to-plane ICP. Each data point takes its nearest front-facing posed CAD sample."""
    R, t = sc.H[:3, :3].copy(), sc.H[:3, 3].copy()
    nmatch = 0
    for it in range(iters):
        th = thr[min(it, len(thr) - 1)]
        Xc = sc.P @ R.T + t; Nw = sc.N @ R.T
        Xc, Nw = ih._front(Xc, Nw, c)
        if len(Xc) < 20:
            break
        dist, j = cKDTree(Xc).query(Pk, distance_upper_bound=th)
        ok = np.isfinite(dist)
        if normal_deg is not None:
            cosang = np.einsum('ij,ij->i', np.nan_to_num(Nk[ok]), Nw[j[ok]])
            sel = np.where(ok)[0][cosang > np.cos(np.radians(normal_deg))]
        else:
            sel = np.where(ok)[0]
        if len(sel) < 20:
            break
        nmatch = len(sel)
        n = Nw[j[sel]]; Xk = Xc[j[sel]]; P_ = Pk[sel]
        r = np.einsum('ij,ij->i', n, P_ - Xk)
        J = np.column_stack([n, np.cross(Xk - t, n)])
        delta = np.linalg.solve(J.T @ J + np.diag([1e-6] * 3 + [1e-5] * 3), J.T @ r)
        t = t + delta[:3]
        R = Rotation.from_rotvec(np.clip(delta[3:], -.05, .05)).as_matrix() @ R
    return R, t, nmatch


def palm_G(sc, P_cam, occ, normals, X, var):
    """Palm registration under X_hat (the only calibration input). Returns G = X_hat X_true^-1 estimate and matches."""
    P = P_cam @ X[:3, :3].T + X[:3, 3]
    dO, _ = cKDTree(occ).query(P)
    keep = dO > g2.OCC_MM / 1000.
    Vw = sc.P @ sc.H[:3, :3].T + sc.H[:3, 3]
    dd, _ = cKDTree(Vw).query(P, distance_upper_bound=g2.PALM_BAND_MM / 1000.)
    keep &= np.isfinite(dd)
    idx = np.where(keep)[0]
    Pk = P[idx]
    if var['mode'] == 'm2m':
        R, t = ih._icp(sc.P, sc.N, cKDTree(Pk), Pk, sc.H[:3, :3].copy(), sc.H[:3, 3].copy(), X[:3, 3].copy(),
                       20, g2.PALM_THR)
        nmatch = len(Pk)
    else:
        Nk = normals[idx] @ X[:3, :3].T
        R, t, nmatch = icp_d2m(sc, Pk, Nk, X[:3, 3], 20, g2.PALM_THR, var['normal_deg'])
    GR = R @ sc.H[:3, :3].T
    return g2.pose(GR, t - GR @ sc.H[:3, 3]), nmatch


def sample_posture(sc, q0, rng, i):
    """Same posture mix as the study: arm amplitude alternates 0.25/0.6 rad, every third frame has the dock posture."""
    mode = 'dock' if i % 3 == 0 else 'mixed'
    return sc.sample_q(rng, q0, arm_amp=.6 if i % 2 else .25, fingers=mode)


def check(sc, q0, X, seed, var, noise=True, drop=True, n=N_FRAMES):
    """Frame-averaged palm statistic under X. Refused frames are reported and excluded from the mean."""
    rng = np.random.default_rng(seed)
    rows = []
    for i in range(n):
        q = sample_posture(sc, q0, rng, i)
        P, occ, lab, nrm = frames(sc, q, rng, noise=noise, drop=drop)
        G, nm = palm_G(sc, P, occ, nrm, X, var)
        rows.append(dict(v=vec6(G).tolist(), nmatch=int(nm), accepted=bool(nm >= var['minmatch'])))
    acc = np.array([r['v'] for r in rows if r['accepted']])
    m = acc.mean(0)
    sem = acc.std(0, ddof=1) / np.sqrt(len(acc)) if len(acc) > 1 else np.full(6, np.nan)
    b = float(np.linalg.norm(m[:3]) + np.linalg.norm(m[3:]))
    # bootstrap over accepted frames for the sampling spread of the statistic
    bs = np.random.default_rng(seed + 1).integers(0, len(acc), size=(2000, len(acc)))
    bm = acc[bs].mean(1)
    bsd = float(np.std(np.linalg.norm(bm[:, :3], axis=1) + np.linalg.norm(bm[:, 3:], axis=1)))
    return dict(mean_vec_mm=m.tolist(), sem_vec_mm=sem.tolist(), beta_mm=b, beta_boot_sd_mm=bsd,
                n_frames=len(rows), n_refused=int(len(rows) - len(acc)), frame_nmatch_median=float(np.median([r['nmatch'] for r in rows])))


def calibrate(vroot, draw):
    """4e procedure on the shared wrist root (no per-draw copy). Same seeds and retries as ic.produce."""
    q0 = np.asarray(ic.observe_qpos(vroot, 'S13'))[7:50]
    for r in range(ic.MAX_ATTEMPTS):
        seed = draw + 1000 * r
        res = hs.simulate_board(vroot, q0, seed, he.TAG_SIZE_M, ic.SIGMA_PX, n_poses=ic.N_POSES, pert=ic.POSE_PERTURB)
        if not res['ok']:
            continue
        qa = he.loo_qa(res['W'], res['C'])
        if qa['passed']:
            return np.asarray(res['X'], float), dict(attempt=r, seed=seed, qa_rms_mm=float(qa['rms_mm']))
    return None, None


def scene_and_truth(out):
    vroot = build_wrist_root(out / 'wrist_root')
    sc = g2.Scene(vroot)
    q0 = np.asarray(ic.observe_qpos(vroot, 'S13'))[7:50]
    sc.set_q(q0)
    return vroot, sc, q0, sc.X_true()


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('stage', choices=['diag', 'fresh', 'inject', 'summary'])
    a = ap.parse_args()
    if a.stage == 'summary':
        return summary()
    out = Path(STORE) / f'g2b_{a.stage}'; out.mkdir(parents=True, exist_ok=True)
    vroot, sc, q0, X_true = scene_and_truth(out)
    frag = {}
    if a.stage == 'diag':
        nsc = g2.palm_cad(sc.m, nsamp=200000)
        cfgs = {'m2m': (M2M, True, True, None), 'm2m_nonoise': (M2M, False, True, None),
                'm2m_dense': (M2M, True, True, 'dense'), 'd2m': (D2M, True, True, None), 'v2': (V2, True, True, None)}
        for seed in DIAG_SEEDS:
            for name, (var, nz, dr, extra) in cfgs.items():
                if extra == 'dense':
                    sc.P, sc.N = nsc[0], nsc[1]
                else:
                    sc.P, sc.N, _, _ = g2.palm_cad(sc.m)
                frag[f'{name}_{seed}'] = check(sc, q0, X_true, seed, var, noise=nz, drop=dr)
                print(name, seed, round(frag[f'{name}_{seed}']['beta_mm'], 3), flush=True)
    elif a.stage == 'fresh':
        for seed in FRESH_SEEDS:
            frag[f'exact_v2_{seed}'] = check(sc, q0, X_true, seed, V2)
            frag[f'exact_m2m_{seed}'] = check(sc, q0, X_true, seed, M2M)
            print('exact', seed, round(frag[f'exact_v2_{seed}']['beta_mm'], 3), flush=True)
        cal = {}
        for dr_ in CAL_DRAWS:
            Xh, info = calibrate(vroot, dr_)
            if Xh is None:
                cal[str(dr_)] = dict(failed=True); print('draw', dr_, 'failed', flush=True); continue
            row = dict(info, beta_true_mm=beta_mm(Xh @ g2.inv(X_true)))
            row['v2'] = check(sc, q0, Xh, CHECK_SEED, V2)
            row['m2m'] = check(sc, q0, Xh, CHECK_SEED, M2M)
            cal[str(dr_)] = row
            print('draw', dr_, 'beta_true', round(row['beta_true_mm'], 3), 'v2', round(row['v2']['beta_mm'], 3),
                  'm2m', round(row['m2m']['beta_mm'], 3), flush=True)
        frag['calibrations'] = cal
    else:
        rng = np.random.default_rng(20261221)
        rows = []
        for mag in INJECT_MM:
            for k in range(INJECT_DIRS):
                Xp = g2.perturb(X_true, mag, .3, rng)
                rows.append(dict(t_mm=mag, beta_true_mm=beta_mm(Xp @ g2.inv(X_true)),
                                 v2=check(sc, q0, Xp, CHECK_SEED, V2)))
                print('inject', mag, k, round(rows[-1]['v2']['beta_mm'], 3), flush=True)
        frag['inject'] = rows
    (out / f'fragment_{a.stage}.json').write_text(json.dumps(frag, indent=1, default=float) + '\n')
    print('wrote fragment', a.stage)


def clopper_pearson(k, n, alpha=.05):
    from scipy.stats import beta as B
    lo = 0. if k == 0 else B.ppf(alpha / 2, k, n - k + 1)
    hi = 1. if k == n else B.ppf(1 - alpha / 2, k + 1, n - k)
    return float(lo), float(hi)


def summary():
    """Merge the stage fragments into the committed statistics-only JSON. Derives the reference budget and the
    decision statistics at the provisional threshold, without registering it."""
    root = Path(STORE)
    frags = {}
    for st in ('diag', 'fresh', 'inject'):
        f = root / f'g2b_{st}' / f'fragment_{st}.json'
        frags.update(json.loads(f.read_text()) if f.exists() else {})
    fresh = [frags[f'exact_v2_{s_}'] for s_ in FRESH_SEEDS]
    bm = np.array([r['beta_mm'] for r in fresh])
    reg = dict(v2_beta_mm_by_seed=bm.tolist(), v2_beta_mm_mean=float(bm.mean()),
               v2_beta_mm_se_across_seeds=float(bm.std(ddof=1) / np.sqrt(len(bm))),
               m2m_beta_mm_by_seed=[frags[f'exact_m2m_{s_}']['beta_mm'] for s_ in FRESH_SEEDS])
    cals = frags.get('calibrations', {})
    ok = [(float(v['beta_true_mm']), float(v['v2']['beta_mm']), float(v['m2m']['beta_mm'])) for v in cals.values() if not v.get('failed')]
    A = 2.0; Z = g2.Z; L = g2.L_M
    if not fresh: raise SystemExit('no fresh-seed fragments')
    # reference budget (provisional, see the 4g2 proposal): measured registration bias at exact X + 1.1 mm assumed
    sigma = float(np.mean([r['beta_boot_sd_mm'] for r in fresh]))
    r_budget = reg['v2_beta_mm_mean'] + Z * sigma + 1.1   # upper bound of the registration bias, as in the 4g2 proposal
    T = A + r_budget + Z * sigma
    dec = {}
    if ok:
        bt = np.array([o[0] for o in ok]); v2 = np.array([o[1] for o in ok]); m2 = np.array([o[2] for o in ok])
        inb = bt <= A; outb = bt > A
        dec = dict(n_draws=len(ok), beta_true_mm=bt.tolist(), beta_hat_v2_mm=v2.tolist(), beta_hat_m2m_mm=m2.tolist(),
                   provisional_T_mm=float(T),
                   in_budget_n=int(inb.sum()), in_budget_rejected_v2=int((v2[inb] > T).sum()),
                   out_budget_n=int(outb.sum()), out_budget_rejected_v2=int((v2[outb] > T).sum()))
        dec['in_budget_false_reject_CP95'] = clopper_pearson(dec['in_budget_rejected_v2'], dec['in_budget_n']) if dec['in_budget_n'] else None
        dec['out_budget_power_CP95'] = clopper_pearson(dec['out_budget_rejected_v2'], dec['out_budget_n']) if dec['out_budget_n'] else None
        dec['refused_frames_total_v2'] = int(sum(v['v2']['n_refused'] for v in cals.values() if not v.get('failed')))
    inj = frags.get('inject', [])
    injd = [dict(t_mm=r['t_mm'], beta_true_mm=r['beta_true_mm'], beta_hat_v2_mm=r['v2']['beta_mm'],
                 n_refused=r['v2']['n_refused']) for r in inj]
    diag = {k: dict(beta_mm=v['beta_mm'], beta_boot_sd_mm=v['beta_boot_sd_mm'], mean_vec_mm=v['mean_vec_mm'],
                    sem_vec_mm=v['sem_vec_mm'], n_refused=v['n_refused'])
            for k, v in frags.items() if k.split('_')[-1] in [str(s_) for s_ in DIAG_SEEDS] and k.rsplit('_', 1)[0] in
            ('m2m', 'm2m_nonoise', 'm2m_dense', 'd2m', 'v2')}
    res = dict(schema='4g2b_palm_bias/1', dev_only=True, simulation_only=True, not_registered=True,
               acceptable_mm=A, L_m=L, z=Z, diag_seeds=DIAG_SEEDS, fresh_frame_seeds=FRESH_SEEDS,
               check_frame_seed=CHECK_SEED, calibration_draws=CAL_DRAWS, frames_per_check=N_FRAMES,
               diagnostic_ladder=diag, reduced_bias_exact_X=reg, reduced_bias_budget_provisional=dict(
                   r_mm=r_budget, sigma_mm=sigma, T_mm=T, note='r = mean registration bias + Z*sigma + 1.1 mm assumed. NOT registered.'),
               calibrations=cals, decision=dec, injection=injd)
    (_HERE / '4g2b_palm_bias_20261216.json').write_text(json.dumps(res, indent=1, default=float) + '\n')
    print('wrote summary')


if __name__ == '__main__':
    main()
