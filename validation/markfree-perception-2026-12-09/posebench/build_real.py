"""Realistic variant of build.py + build_views.py (same recorded runs, same ticks, same modes o / hand / placed,
same cameras, same true part poses). Adds what a real cell adds and the simulator does not:

  1. Depth noise (structured-light/stereo-like), applied to the clean render of the TRUE camera:
       sigma(z) = 1 mm + 2.5 mm * z^2   (z in m, per pixel, Gaussian)
       3 % random dropout (depth = 0)
       edge dropout: depth = 0 where |grad depth| > 2 cm/px (gradient of the clean depth, Euclidean norm)
       depth beyond 3 m treated as no return (depth = 0), matching the 3 m cut in build.py's mask
  2. Misregistered empty reference. The robot knows only its ESTIMATED camera pose T_est = T_true @ E, where E
     is a rigid error (random axis, random direction, fixed magnitude) in the camera frame:
       'reg': translation 2 mm, rotation 0.2 deg   (rack-referenced)
       'dr' : translation 10 mm, rotation 0.5 deg  (dead-reckoned)
     The empty reference (parts hidden, robot/rack geometry kept) is rendered from T_est, noise-free (CAD render).
     The region (source pocket volume, hand neighbourhood or destination pocket volume) is back-projected from the
     NOISY depth with T_est (the pocket and hand-site geometry are taken as known exactly).
  3. Mask = |noisy depth - empty_est depth| > 8 mm, within the region, with noisy depth > 0 and < 3 m, then a 3x3
     binary opening, then the largest 4-connected component; if that is < 300 px the mask is empty.

Each error draw is independent per (seed, level, camera, mode, order): one fixed RNG stream per sample, so a rerun
reproduces the same data. Saved per sample (npz):
  rgb (uint8), depth (noisy, m, float32, 0 = invalid), mask (bool), K,
  T_cam        = BELIEVED camera pose (perturbed; what the robot uses; the FoundationPose runner's 'seat' prior reads this),
  T_cam_true   = true camera pose (scoring only),
  T_part       = true part pose, world (scoring only),
  T_part_cam   = true part pose in the TRUE camera frame (scoring only; runner's ground truth),
  part, slot, mode, phase, level, pert_t_mm, pert_r_deg (the magnitudes actually applied).

Mask-building helpers are numpy-only (the latency venv has no scipy).

Usage: build_real.py <out_root> <seed> [<seed> ...]   (writes <out_root>/<level>/s<seed>/ for reg and dr)
Env: MUJOCO_GL=egl. Recorded runs: RUN_ROOT/stock-posture3-gh-<seed>-head-wrist-rgbd-shipment (same run that
build.py was matched to; see REAL_RESULTS.md).
"""
import sys, os, json, numpy as np, mujoco

RUN_ROOT = '/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
LEVELS = {'reg': dict(t_mm=2.0, r_deg=0.2, id=1), 'dr': dict(t_mm=10.0, r_deg=0.5, id=2)}
CAMS = {'g1_head_rgb': 0, 'grasp_face_depth': 1}
MODES = {'o': 0, 'hand': 1, 'placed': 2}
MASK_T = 0.008        # m, |noisy - empty_est| threshold
MIN_PX = 300          # largest component must have at least this many px
EDGE_T = 0.02         # m/px
DROP = 0.03
RANGE_M = 3.0
MARK = ('dot', 'mark', 'metro', 'label', 'datum', 'inspection')
W, H = 640, 360


def rodrigues(w):
    a = np.linalg.norm(w)
    if a < 1e-12:
        return np.eye(3)
    k = w / a
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * Kx + (1 - np.cos(a)) * Kx @ Kx


def perturb(Tc, rng, t_mm, r_deg):
    """Tc @ E, E = rigid error in the camera frame: random direction translation of t_mm, random axis rotation r_deg."""
    E = np.eye(4)
    u = rng.normal(size=3); u /= np.linalg.norm(u)
    E[:3, 3] = u * t_mm / 1000.
    a = rng.normal(size=3); a /= np.linalg.norm(a)
    E[:3, :3] = rodrigues(np.radians(r_deg) * a)
    return Tc @ E


def sense(dep, rng):
    """Structured-light/stereo-like depth noise + dropouts (see module doc)."""
    z = dep.astype(np.float64)
    valid = z > 0
    noisy = z + rng.normal(size=z.shape) * (1e-3 + 2.5e-3 * z ** 2)
    gv, gu = np.gradient(z)
    edge = np.hypot(gu, gv) > EDGE_T
    drop = rng.random(z.shape) < DROP
    return np.where(valid & ~edge & ~drop & (noisy < RANGE_M) & (noisy > 0), noisy, 0.0)


def opening3(m):
    """Binary opening with a 3x3 square (erode then dilate), numpy only."""
    p = np.pad(m, 1, constant_values=False)
    er = np.ones_like(m)
    for dv in range(3):
        for du in range(3):
            er &= p[dv:dv + m.shape[0], du:du + m.shape[1]]
    q = np.pad(er, 1, constant_values=False)
    out = np.zeros_like(m)
    for dv in range(3):
        for du in range(3):
            out |= q[dv:dv + m.shape[0], du:du + m.shape[1]]
    return out


def largest_component(m):
    """Largest 4-connected component (iterative flood fill). Returns (mask, size)."""
    lab = np.zeros(m.shape, np.int32); best, best_n, cur = None, 0, 0
    H_, W_ = m.shape
    for v0, u0 in zip(*np.nonzero(m)):
        if lab[v0, u0]:
            continue
        cur += 1; stack = [(v0, u0)]; lab[v0, u0] = cur; pts = []
        while stack:
            v, u = stack.pop(); pts.append((v, u))
            for dv, du in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                a, b = v + dv, u + du
                if 0 <= a < H_ and 0 <= b < W_ and m[a, b] and not lab[a, b]:
                    lab[a, b] = cur; stack.append((a, b))
        if len(pts) > best_n:
            best_n, best = len(pts), pts
    out = np.zeros(m.shape, bool)
    if best is not None:
        vv, uu = zip(*best); out[list(vv), list(uu)] = True
    return out, best_n


def make_mask(noisy, empty_est, region):
    m = (np.abs(noisy - empty_est) > MASK_T) & region & (noisy > 0) & (noisy < RANGE_M) & (empty_est > 0)
    m = opening3(m)
    lc, n = largest_component(m)
    return lc if n >= MIN_PX else np.zeros_like(m)


def main():
    out_root, seeds = sys.argv[1], sys.argv[2:]
    for seed in seeds:
        run = f'{RUN_ROOT}/stock-posture3-gh-{seed}-head-wrist-rgbd-shipment'
        m = mujoco.MjModel.from_xml_path(run + '/scene.xml'); d = mujoco.MjData(m)
        tr = np.load(run + '/trajectory.npz', allow_pickle=True)
        ph, oi, q, ss, ts = tr['phase'], tr['order_index'], tr['qpos'], tr['source_slot'], tr['target_slot']
        for g in range(m.ngeom):
            n = m.geom(g).name or ''
            if n.startswith('part_') and any(k in n for k in MARK):
                m.geom_group[g] = 5
        ren = mujoco.Renderer(m, H, W); opt = mujoco.MjvOption(); opt.geomgroup[3] = 1; opt.geomgroup[5] = 0
        part_geoms = np.array([g for g in range(m.ngeom) if (m.geom(g).name or '').startswith('part_')])

        def render(cam, depth, hide_parts=False):
            if hide_parts:
                m.geom_group[part_geoms] = 5
            ren.update_scene(d, camera=cam, scene_option=opt)
            if depth:
                ren.enable_depth_rendering()
            img = ren.render().copy(); ren.disable_depth_rendering()
            if hide_parts:
                for g in part_geoms:
                    m.geom_group[g] = 5 if any(k in (m.geom(g).name or '') for k in MARK) else 3
            return img

        def set_cam(cam, T):   # overwrite the camera pose used by the renderer (OpenCV T -> MuJoCo xmat)
            c = m.camera(cam).id; d.cam_xpos[c] = T[:3, 3]; d.cam_xmat[c] = (T[:3, :3] @ np.diag([1, -1, -1])).ravel()

        def K_of(cam):
            fovy = m.cam_fovy[m.camera(cam).id]; f = H / 2 / np.tan(np.radians(fovy) / 2)
            return np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.]])

        def cam_pose(cam):
            c = m.camera(cam).id; T = np.eye(4); T[:3, :3] = d.cam_xmat[c].reshape(3, 3) @ np.diag([1, -1, -1])
            T[:3, 3] = d.cam_xpos[c]; return T

        gsite = m.site('grasp_center').id
        v_, u_ = np.mgrid[0:H, 0:W]

        def backproject(dep, K, T):
            z = dep
            X = np.stack([(u_ - K[0, 2]) * z / K[0, 0], (v_ - K[1, 2]) * z / K[1, 1], z, np.ones_like(z)], -1) @ T.T
            return X[..., :3]

        def pick_tick(k, mode):
            if mode == 'o':
                w = np.where((oi == k) & (ph == 'reach_pre'))[0]
                return w[-1] if len(w) else None
            if mode == 'hand':
                for p, which in (('orient_payload', -1), ('inspect_load', -1), ('carry', 'mid')):
                    w = np.where((oi == k) & (ph == p))[0]
                    if len(w):
                        return w[len(w) // 2] if which == 'mid' else w[which]
                return None
            w = np.where((oi == k) & (ph == 'verify_placement'))[0]
            if len(w):
                return w[0]
            w = np.where((oi == k) & (ph == 'withdraw'))[0]
            return w[-1] if len(w) else None

        rows = []
        for mode in MODES:
            for k in range(min(15, int(oi.max()) + 1)):
                i = pick_tick(k, mode)
                if i is None:
                    continue
                d.qpos[:] = q[i]; mujoco.mj_forward(m, d)
                ap = tr['active_part'][i]; part = ap if isinstance(ap, str) and str(ap).startswith('part_') else f'part_{int(ap) + 1:02d}'
                Tp = np.eye(4); Tp[:3, :3] = d.xmat[m.body(part).id].reshape(3, 3); Tp[:3, 3] = d.xpos[m.body(part).id]
                if mode == 'o':
                    slot = int(ss[i]); shelf = m.geom(f'source_cell{slot + 1:02d}_shelf').id
                else:
                    slot = int(ts[i]); shelf = m.geom(f'target_cell{slot + 1:02d}_shelf').id
                if mode in ('o', 'placed'):
                    Ts = np.eye(4); Ts[:3, :3] = d.geom_xmat[shelf].reshape(3, 3); Ts[:3, 3] = d.geom_xpos[shelf]; hs = m.geom_size[shelf]
                for cam in ('g1_head_rgb', 'grasp_face_depth'):
                    Tc_true = cam_pose(cam); K = K_of(cam)
                    rgb = render(cam, False); dep_clean = render(cam, True)
                    for level, L in LEVELS.items():
                        rng = np.random.default_rng([int(seed), L['id'], CAMS[cam], MODES[mode], k, 0])
                        rng_n = np.random.default_rng([int(seed), L['id'], CAMS[cam], MODES[mode], k, 1])
                        Tc_est = perturb(Tc_true, rng, L['t_mm'], L['r_deg'])
                        noisy = sense(dep_clean, rng_n)
                        set_cam(cam, Tc_est)
                        empty_est = render(cam, True, hide_parts=True)
                        set_cam(cam, Tc_true)  # restore (next tick re-runs mj_forward anyway)
                        # region from the BELIEVED camera (robot's estimate) and the noisy depth
                        X = backproject(noisy, K, Tc_est)
                        if mode in ('o', 'placed'):
                            Lc = X @ Ts[:3, :3] - Ts[:3, 3] @ Ts[:3, :3]
                            region = (np.abs(Lc[..., 0]) < hs[0] + .01) & (np.abs(Lc[..., 1]) < hs[1] + .01) & \
                                     (Lc[..., 2] > hs[2] - .005) & (Lc[..., 2] < hs[2] + .17)
                        else:
                            region = np.linalg.norm(X - d.site_xpos[gsite], axis=-1) < .35
                        mask = make_mask(noisy, empty_est, region)
                        name = f'{mode}{k:02d}' if mode != 'hand' else f'hand{k:02d}'
                        if mode == 'placed':
                            name = f'placed{k:02d}'
                        od = f'{out_root}/{level}/s{seed}'; os.makedirs(od, exist_ok=True)
                        f = f'{od}/{name}_{"head" if "head" in cam else "wrist"}.npz'
                        np.savez_compressed(f, rgb=rgb, depth=noisy.astype(np.float32), mask=mask, K=K,
                                            T_cam=Tc_est, T_cam_true=Tc_true, T_part=Tp,
                                            T_part_cam=np.linalg.inv(Tc_true) @ Tp, part=part, slot=slot,
                                            mode=mode, phase=str(ph[i]), level=level,
                                            pert_t_mm=L['t_mm'], pert_r_deg=L['r_deg'])
                        rows.append(dict(file=os.path.basename(f), level=level, part=part, slot=slot, mode=mode,
                                         phase=str(ph[i]), cam=cam, mask_px=int(mask.sum())))
                        print(level, name, cam, 'mask', int(mask.sum()), flush=True)
        for level in LEVELS:
            od = f'{out_root}/{level}/s{seed}'; os.makedirs(od, exist_ok=True)
            json.dump([r for r in rows if r['level'] == level], open(f'{od}/index_real.json', 'w'), indent=1)
        print('seed', seed, 'done', len(rows), 'rows', flush=True)


if __name__ == '__main__':
    main()
