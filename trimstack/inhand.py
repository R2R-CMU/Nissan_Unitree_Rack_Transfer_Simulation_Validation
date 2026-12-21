"""Policy-side estimate of the held part pose in the right-wrist frame (Amendment 4, revision 4a).

Inputs allowed: 43 joint encoders (through approach.xml kinematics with the base at identity,
which cancels in every wrist-to-camera and wrist-to-part relation), one depth frame from the
configured camera, the grasp-library prior (inverse of the candidate T_part_hand), the public
CAD and the frame age. Not used: base pose, part pose, contacts, segmentation, simulator IDs.

Method (4a): back-face CAD samples are culled at every iteration (only samples whose posed
normal faces the camera are matched). Robot meshes are masked by area-sampled FK surface
points within 12 mm. Each observed point is counted once. The residual scale is a MAD over a
10 mm band, so truncation at the inlier band does not understate it. The covariance adds a
model-error floor and a correlation factor, both calibrated on dev seeds only.
Refusal reasons are returned; nothing is substituted.
"""
from functools import lru_cache
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .vision import _kinematics, _cad, intrinsics

CAMERAS = ('g1_head_rgb', 'wrist_cam')
# Calibrated on dev seed 0 frames only (see Amendment 4a). Values are frozen before held-out.
MODEL_FLOOR_MM = 3.0   # Amendment 4a: smallest grid value with p95 chi-square(3) <= 7.81 on dev S13 seed-0 frames
CORR_FACTOR = 1.0    # Amendment 4a: no extra correlation inflation was needed on the same dev frames
# Amendment 4b: stated wrist-to-camera calibration tolerance, uniform, so sigma = bound / sqrt(3).
EXT_TRANS_BOUND_MM = 2.0
EXT_ROT_BOUND_DEG = 0.5
GATE = dict(points=150, inliers=60, band_mm=10., residual_mm=2.5, inlier_fraction=.15,
            sigma_t_mm=2.5, sigma_r_deg=1.5, prior_mm=120., prior_deg=40.,
            ambiguity_mm=5., ambiguity_deg=3.)
OCCLUDER_MM = 12.
MAX_AGE_S = .150
MESH_SAMPLE = 200000


def refused(cam, reason):
    """Same record layout as a registration attempt, used when no estimate is attempted."""
    return dict(ok=False, camera=cam, T_wrist_part=None, reason=reason, sigma_t_mm=None, sigma_r_deg=None,
                covariance=None, inliers=0, inlier_fraction=0., residual_mm=None, points=0, starts=0)


@lru_cache(4)
def _mesh_samples(root):
    """Area-weighted surface samples of every robot mesh, in each geom's local frame. Cached per model."""
    m = _kinematics(root)
    rng = np.random.default_rng(7)
    geoms, local = [], []
    for g in range(m.ngeom):
        if m.geom_type[g] != mj.mjtGeom.mjGEOM_MESH:
            continue
        mid = m.geom_dataid[g]
        va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
        V = m.mesh_vert[va:va + vn].astype(float)
        F = m.mesh_face[fa:fa + fn]
        tri = V[F]
        area = .5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
        geoms.append((g, V, tri, area))
    total = sum(a.sum() for _, _, _, a in geoms)
    for g, V, tri, area in geoms:
        k = max(int(MESH_SAMPLE * area.sum() / total), 1)
        if area.sum() <= 0:
            continue
        pick = rng.choice(len(tri), size=k, p=area / area.sum())
        u = rng.random((k, 2))
        flip = u.sum(1) > 1
        u[flip] = 1 - u[flip]
        a, b = tri[pick, 0], tri[pick, 1]
        c = tri[pick, 2]
        p = a + u[:, :1] * (b - a) + u[:, 1:] * (c - a)
        local.append((np.full(k, g), p))
        local.append((np.full(len(V), g), V))  # keep every vertex as well
    gid = np.concatenate([x[0] for x in local])
    pts = np.vstack([x[1] for x in local])
    return gid, pts


def _fk(root, joints):
    model = _kinematics(str(Path(root).resolve()))
    d = mj.MjData(model)
    q = np.zeros(model.nq)
    q[3] = 1.
    q[7:] = joints
    d.qpos[:] = q
    mj.mj_kinematics(model, d)
    mj.mj_camlight(model, d)  # camera poses are computed here, as in vision.make_spec
    return model, d


def _pose(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def _inv(T):
    R, t = T[:3, :3], T[:3, 3]
    return _pose(R.T, -R.T @ t)


def _occluders(root, d, wrist_T_inv):
    """Robot surface samples (area sampled and all vertices) in the wrist frame, from encoder FK only."""
    gid, pts = _mesh_samples(str(Path(root).resolve()))
    R = d.geom_xmat.reshape(-1, 3, 3)[gid]
    t = d.geom_xpos[gid]
    X = np.einsum('nij,nj->ni', R, pts) + t
    return X @ wrist_T_inv[:3, :3].T + wrist_T_inv[:3, 3]


def _rot_angle(R):
    return float(np.degrees(np.linalg.norm(Rotation.from_matrix(R).as_rotvec())))


def _skew(v):
    return np.array([[0., -v[2], v[1]], [v[2], 0., -v[0]], [-v[1], v[0], 0.]])


def extrinsic_covariance(t, c, Sigma_e=None):
    """6x6 pose covariance (origin translation, rotation) from the wrist-to-camera error e = (e_t, e_r).
    Default is the uncalibrated 4b tolerance; Sigma_e overrides it (Amendment 4c calibration covariance).
    Lever arm d = t - c; first order: dt = -e_t + [d]x e_r, dw = -e_r."""
    if Sigma_e is None:
        st2 = (EXT_TRANS_BOUND_MM / 1000.) ** 2 / 3.
        sr2 = np.radians(EXT_ROT_BOUND_DEG) ** 2 / 3.
        Sigma_e = np.diag([st2] * 3 + [sr2] * 3)
    S = _skew(np.asarray(t, float) - np.asarray(c, float))
    M = np.block([[-np.eye(3), S], [np.zeros((3, 3)), -np.eye(3)]])
    return M @ np.asarray(Sigma_e, float) @ M.T


def _front(X, Nw, c):
    """Keep CAD samples whose posed normal faces the camera centre c (back faces are culled)."""
    keep = np.einsum('ij,ij->i', Nw, c - X) > 0
    return X[keep], Nw[keep]


def _icp(Vs, Ns, tree, P, R, t, c, iters, thresholds):
    for it in range(iters):
        thr = thresholds[min(it, len(thresholds) - 1)]
        X = Vs @ R.T + t
        Nw = Ns @ R.T
        X, Nw = _front(X, Nw, c)
        if len(X) < 20:
            break
        dist, j = tree.query(X, distance_upper_bound=thr)
        keep = np.isfinite(dist)
        if keep.sum() < 20:
            break
        n = Nw[keep]
        Xk = X[keep]
        r = np.einsum('ij,ij->i', n, P[j[keep]] - Xk)
        J = np.column_stack([n, np.cross(Xk - t, n)])
        A = J.T @ J + np.diag([1e-6, 1e-6, 1e-6, 1e-5, 1e-5, 1e-5])
        delta = np.linalg.solve(A, J.T @ r)
        t = t + delta[:3]
        R = Rotation.from_rotvec(np.clip(delta[3:], -.05, .05)).as_matrix() @ R
    return R, t


def _score(Vs, Ns, tree, R, t, c, thr=.003):
    X, _ = _front(Vs @ R.T + t, Ns @ R.T, c)
    if not len(X):
        return 0
    dist, _ = tree.query(X, distance_upper_bound=thr)
    return int(np.isfinite(dist).sum())


def _score_all(Vs, Ns, tree, Rs, ts, c, P, thr=.003):
    """Amendment 4l speed variant of _score for all starts at once: identical counts per start.

    A voxel grid of P (cell 1.01 thr) marks every cell within one cell of an observed point. A sample
    whose own cell is unmarked has no observed point within thr, so it cannot count. The remaining
    samples are counted with the same tree query as _score.
    """
    cell = thr * 1.01
    lo = P.min(axis=0) - 2 * cell
    idx_p = np.floor((P - lo) / cell).astype(int)
    shape = idx_p.max(axis=0) + 3
    occ = np.zeros(shape, bool)
    occ[tuple(idx_p.T)] = True
    near = occ.copy()
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                near |= np.roll(occ, (dx, dy, dz), axis=(0, 1, 2))
    Rt = Rs.transpose(0, 2, 1)
    X = np.matmul(Vs, Rt) + ts[:, None, :]
    Nw = np.matmul(Ns, Rt)
    keep = np.einsum('sni,sni->sn', Nw, c - X) > 0
    owner = np.nonzero(keep)[0]
    Q = X[keep]
    ci = np.floor((Q - lo) / cell).astype(int)
    inside = np.all((ci >= 0) & (ci < shape), axis=1)
    cand = np.zeros(len(Q), bool)
    cand[inside] = near[tuple(ci[inside].T)]
    owner, Q = owner[cand], Q[cand]
    dist, _ = tree.query(Q, distance_upper_bound=thr)
    fin = np.isfinite(dist)
    return np.bincount(owner[fin], minlength=len(Rs)).astype(int)


SELECTIONS = (None, '4j', '4l')
RATIO_4L = 1.05        # Amendment 4l section 2: distinct fit with r_j <= 1.05 r_selected is ambiguous
MIN_BAND_4L = 60       # Amendment 4l section 1: fewer band points than this gives r = inf


def dense_residual(V, N, P, R, t, c):
    """Amendment 4l section 1: robust dense residual of one refined fit (metres).

    Poses the dense CAD set (V, N), culls to front-facing samples, takes the nearest-sample
    point-to-plane distance of every observed point within the 10 mm band, and returns
    1.4826 * median |d| over band points, with the band count. Fewer than 60 band points gives inf.
    """
    X, Nw = _front(V @ R.T + t, N @ R.T, c)
    if len(X) < 20:
        return np.inf, 0
    dist, k = cKDTree(X).query(P, distance_upper_bound=GATE['band_mm'] / 1000.)
    band = np.isfinite(dist)
    n_band = int(band.sum())
    if n_band < MIN_BAND_4L:
        return np.inf, n_band
    rb = np.einsum('ij,ij->i', Nw[k[band]], P[band] - X[k[band]])
    return float(1.4826 * np.median(np.abs(rb))), n_band


def select_4l(residuals, scores):
    """Amendment 4l section 1: index of argmin dense residual; exact ties go to the higher sparse score."""
    return min(range(len(residuals)), key=lambda i: (residuals[i], -scores[i]))


def ambiguous_4l(fits, residuals, sel, R, t):
    """Amendment 4l section 2. fits: list of (R_i, t_i) refined poses; sel: index of the selected fit.

    Distinct means more than ambiguity_mm / ambiguity_deg from the final (R, t), as in the current test.
    The selected index is excluded. Refused when a distinct fit has r_j <= 1.05 * r_selected.
    """
    for j, (R2, t2) in enumerate(fits):
        if j == sel:
            continue
        if np.linalg.norm(t2 - t) * 1000 > GATE['ambiguity_mm'] or _rot_angle(R2.T @ R) > GATE['ambiguity_deg']:
            if residuals[j] <= RATIO_4L * residuals[sel]:
                return True
    return False


CAD_K = (1, 16, 64, 256, 1024)  # neighbour counts tried in turn for unresolved points (fast path)


def _match_fast(V, N, NV, tree, P, R, t, c, band):
    """Fast path of the front-facing nearest-sample match, computed in the CAD frame.

    The CAD tree (built once per part by vision._cad) holds every dense sample. For each observed point
    the nearest neighbours are examined in increasing order and the nearest one that faces the camera is
    taken. This is the nearest front-facing sample within the band whenever the neighbour list is not
    exhausted: a point is resolved once it has a front-facing neighbour, or once fewer neighbours than
    requested lie in the band. Points still unresolved after the largest list use the exact posed match.
    Returns (dist, idx, nfront): per point the distance and global sample index (idx=-1 if none in band),
    and the number of front-facing samples.
    """
    Pc = (P - t) @ R
    cc = (c - t) @ R
    nfront = int(np.count_nonzero(N @ cc > NV))  # n . (c - v) > 0 with NV = n . v precomputed per part
    dist = np.full(len(P), np.inf)
    gidx = np.full(len(P), -1)
    todo = np.arange(len(P))
    for K in CAD_K:
        if not len(todo):
            break
        d, idx = tree.query(Pc[todo], k=K, distance_upper_bound=band)
        d, idx = d.reshape(len(todo), K), idx.reshape(len(todo), K)
        fin = np.isfinite(d)
        safe = np.where(fin, idx, 0)
        front = fin & (np.einsum('pkj,pkj->pk', N[safe], cc - V[safe]) > 0)
        has = front.any(axis=1)
        first = np.argmax(front, axis=1)
        rows = np.arange(len(todo))
        dist[todo[has]] = d[rows, first][has]
        gidx[todo[has]] = idx[rows, first][has]
        todo = todo[(~has) & fin.all(axis=1)]
    if len(todo):
        d_ex, g_ex = _match_exact(V, N, P[todo], R, t, c, band)
        dist[todo] = d_ex
        gidx[todo] = g_ex
    return dist, gidx, nfront


def _match_exact(V, N, P, R, t, c, band):
    """Reference nearest-front-sample match in the posed frame (used by the fast path as a fallback)."""
    X, Nw = V @ R.T + t, N @ R.T
    keep = np.einsum('ij,ij->i', Nw, c - X) > 0
    fidx = np.nonzero(keep)[0]
    dist, k = cKDTree(X[fidx]).query(P, distance_upper_bound=band) if len(fidx) else (np.full(len(P), np.inf), np.zeros(len(P), int))
    gidx = np.append(fidx, -1)[np.minimum(k, len(fidx))]
    return dist, gidx


def dense_residual_fast(V, N, NV, tree, P, R, t, c):
    """Fast path of dense_residual (Amendment 4l section 1), same value and band count."""
    band = GATE['band_mm'] / 1000.
    dist, gidx, nfront = _match_fast(V, N, NV, tree, P, R, t, c, band)
    if nfront < 20:
        return np.inf, 0
    b = np.isfinite(dist)
    n_band = int(b.sum())
    if n_band < MIN_BAND_4L:
        return np.inf, n_band
    rb = np.einsum('ij,ij->i', N[gidx[b]] @ R.T, P[b] - (V[gidx[b]] @ R.T + t))
    return float(1.4826 * np.median(np.abs(rb))), n_band


def estimate_in_hand(root, cam, depth, joints, prior, path, age_s, extrinsic_error=None, calibration=None,
                     selection=None, fast=False):
    """Return one in-hand estimate. prior is T_wrist_part from the grasp library (4x4).

    extrinsic_error is an evaluator-only sensor-error model (4x4 applied to the camera-to-wrist
    transform). The policy never passes it; the default None is the nominal calibration.

    selection: None (default) is the unchanged current behaviour (sparse 800-sample inlier association,
    fits[0] chosen by sparse score, 0.95 support ambiguity test). '4j' uses the dense CAD set for the
    inlier association and keeps fits[0] (Amendment 4j, the comparator). '4l' is '4j' plus the dense
    residual selection and the 5% residual ambiguity test (Amendment 4l).

    fast: False (default) is the reference path. True is a pure speed variant that must issue the same
    decisions and selected fit (see validation/december/inhand_speed_dev_20261216.json).
    """
    if selection not in SELECTIONS:
        raise ValueError('Unknown selection')
    base = refused(cam, '')
    if cam not in CAMERAS:
        raise ValueError('Unknown in-hand camera')
    if not (0 <= age_s <= MAX_AGE_S):
        return dict(base, reason='stale frame')
    prior = np.asarray(prior, float)
    model, d = _fk(root, np.asarray(joints, float))
    camera = d.cam(cam)
    H = d.body('right_wrist_yaw_link')
    T_world_wrist = _pose(H.xmat.reshape(3, 3), H.xpos)
    T_world_cam = _pose(camera.xmat.reshape(3, 3) @ np.diag([1., -1., -1.]), camera.xpos)
    T_wrist_cam = _inv(T_world_wrist) @ T_world_cam
    if calibration is not None:
        # Amendment 4c: the calibrated transform and its covariance replace the FK-nominal camera and the 4b prior.
        T_wrist_cam = np.asarray(calibration['X'], float).copy()
    c_nominal = T_wrist_cam[:3, 3].copy()
    if extrinsic_error is not None:
        T_wrist_cam = T_wrist_cam @ np.asarray(extrinsic_error, float)
    c = T_wrist_cam[:3, 3]
    h, w = depth.shape
    K = intrinsics((h, w))
    V, N, tree_cad = _cad(path)
    NV = np.einsum('ij,ij->i', N, V) if fast else None  # per-part n . v for the fast front count
    radius = float(np.linalg.norm(V, axis=1).max())
    # Depth to wrist-frame points, stride 2 to bound CPU time.
    v, u = np.mgrid[0:h:2, 0:w:2].reshape(2, -1)
    z = depth[v, u].astype(float)
    ok = np.isfinite(z) & (z > .06) & (z < 2.5)
    v, u, z = v[ok], u[ok], z[ok]
    C = np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])
    P = C @ T_wrist_cam[:3, :3].T + T_wrist_cam[:3, 3]
    occ = _occluders(root, d, _inv(T_world_wrist))
    if fast:
        # Kept points lie within radius+.12 of t0, so only occluders within that ball + 12 mm can match them.
        occ = occ[np.linalg.norm(occ - prior[:3, 3], axis=1) < radius + .12 + OCCLUDER_MM / 1000. + .005]
        # Bounded query: distances beyond the 12 mm bound come back as inf, so the reference keep test is unchanged.
        dist_occ, _ = cKDTree(occ).query(P, distance_upper_bound=OCCLUDER_MM / 1000.)
        P = P[dist_occ > OCCLUDER_MM / 1000.]
    else:
        dist_occ, _ = cKDTree(occ).query(P)
        P = P[dist_occ > OCCLUDER_MM / 1000.]
    t0 = prior[:3, 3]
    P = P[np.linalg.norm(P - t0, axis=1) < radius + .12]
    base['points'] = int(len(P))
    if len(P) < GATE['points']:
        return dict(base, reason='no visible surface')
    if len(P) > 4000:
        P = P[np.linspace(0, len(P) - 1, 4000).astype(int)]
    tree = cKDTree(P)
    sel = np.linspace(0, len(V) - 1, 800).astype(int)
    Vs, Ns = V[sel], N[sel]
    # Coarse multi-start grid around the prior. The score ranks starts; ICP refines the best 24.
    offsets = np.linspace(-.075, .075, 7)
    grid = np.array(np.meshgrid(offsets, offsets, offsets, indexing='ij')).reshape(3, -1).T
    rotations = [np.eye(3)]
    for axis in np.eye(3):
        for sgn in (-1., 1.):
            rotations.append(Rotation.from_rotvec(sgn * np.radians(15.) * axis).as_matrix())
    starts = []
    for Rr in rotations:
        Rs = Rr @ prior[:3, :3]
        for g in grid:
            starts.append((Rs, t0 + g))
    if fast:
        scores = _score_all(Vs, Ns, tree, np.stack([R0 for R0, _ in starts]), np.stack([t1 for _, t1 in starts]), c, P)
    else:
        scores = np.array([_score(Vs, Ns, tree, R0, t1, c) for R0, t1 in starts])
    order = np.argsort(-scores)[:24]
    fits = []
    for i in order:
        R0, t1 = starts[i]
        R1, t2 = _icp(Vs, Ns, tree, P, R0, t1, c, 12, [.010, .010, .006, .006, .004, .003])
        fits.append((_score(Vs, Ns, tree, R1, t2, c), R1, t2))
    if selection == '4l':
        # Amendment 4l: the refined fit with the smallest dense robust residual is selected.
        if fast:
            residuals = [dense_residual_fast(V, N, NV, tree_cad, P, R1, t2, c)[0] for _, R1, t2 in fits]
        else:
            residuals = [dense_residual(V, N, P, R1, t2, c)[0] for _, R1, t2 in fits]
        fit_sel = select_4l(residuals, [f[0] for f in fits])
        _, R, t = fits[fit_sel]
        # An infinite residual (no fit with 60 band points) is written as None: in_hand.json is strict JSON.
        base.update(selection='4l',
                    selected_dense_residual_mm=None if not np.isfinite(residuals[fit_sel]) else round(residuals[fit_sel] * 1000., 4),
                    fit_dense_residuals_mm=[None if not np.isfinite(r) else round(r * 1000., 4) for r in residuals])
    else:
        fits.sort(key=lambda f: -f[0])
        _, R, t = fits[0]
    R, t = _icp(Vs, Ns, tree, P, R, t, c, 20, [.003])
    base['starts'] = len(starts)
    # Final association: each observed point is matched once, to its nearest front-facing CAD sample.
    # Amendment 4j (selection '4j' and '4l'): the dense CAD set replaces the 800-sample set here.
    Va, Na = (V, N) if selection in ('4j', '4l') else (Vs, Ns)
    if fast and selection == '4l':
        dist, gk, nfront = _match_fast(V, N, NV, tree_cad, P, R, t, c, GATE['band_mm'] / 1000.)
        if nfront < 20:
            return dict(base, reason='weak CAD match')
        band = np.isfinite(dist)
        rb = np.einsum('ij,ij->i', N[gk[band]] @ R.T, P[band] - (V[gk[band]] @ R.T + t))
    else:
        X, Nw = _front(Va @ R.T + t, Na @ R.T, c)
        if len(X) < 20:
            return dict(base, reason='weak CAD match')
        dist, k = cKDTree(X).query(P, distance_upper_bound=GATE['band_mm'] / 1000.)
        band = np.isfinite(dist)
        rb = np.einsum('ij,ij->i', Nw[k[band]], P[band] - X[k[band]])
    scale_mm = float(1.4826 * np.median(np.abs(rb)) * 1000.) if band.any() else np.inf
    inl = dist < .003
    best_n = int(inl.sum())
    base['inliers'] = best_n
    base['inlier_fraction'] = round(best_n / max(len(P), 1), 4)
    base['residual_mm'] = round(scale_mm, 4)
    if best_n < GATE['inliers']:
        return dict(base, reason='weak CAD match')
    if base['inlier_fraction'] < GATE['inlier_fraction']:
        return dict(base, reason='low explanation')
    if selection == '4l':
        # Adapted ambiguity test (Amendment 4l section 2): replaces the 0.95 support test, same gate position.
        if ambiguous_4l([(R2, t2) for _, R2, t2 in fits], residuals, fit_sel, R, t):
            return dict(base, reason='ambiguous fit')
    else:
        # Second, distinct local minimum with almost the same support means the view is ambiguous.
        for n2, R2, t2 in fits[1:]:
            if n2 >= .95 * best_n and (np.linalg.norm(t2 - t) * 1000 > GATE['ambiguity_mm'] or
                                        _rot_angle(R2.T @ R) > GATE['ambiguity_deg']):
                return dict(base, reason='ambiguous fit')
    if scale_mm > GATE['residual_mm']:
        return dict(base, reason='residual too large')
    T = _pose(R, t)
    off_mm = float(np.linalg.norm(t - t0) * 1000.)
    rot_deg = _rot_angle(prior[:3, :3].T @ R)
    if off_mm > GATE['prior_mm'] or rot_deg > GATE['prior_deg']:
        return dict(base, reason='far from grasp prior', prior_offset_mm=round(off_mm, 2),
                    prior_offset_deg=round(rot_deg, 2))
    # Information from the inliers, each observed point counted once. Scale from the MAD band,
    # plus a model-error floor and a correlation factor (both calibrated on dev, see Amendment 4a).
    if fast and selection == '4l':
        n_in = N[gk[inl]] @ R.T
        X_in = V[gk[inl]] @ R.T + t
    else:
        n_in = Nw[k[inl]]
        X_in = X[k[inl]]
    J = np.column_stack([n_in, np.cross(X_in - t, n_in)])
    s2 = (scale_mm / 1000.) ** 2 + (MODEL_FLOOR_MM / 1000.) ** 2
    cov_fit = CORR_FACTOR * s2 * np.linalg.inv(J.T @ J + np.diag([1e-9] * 6))
    cov = cov_fit + extrinsic_covariance(t, c_nominal, None if calibration is None else calibration['cov'])
    sigma_t = np.sqrt(np.diag(cov)[:3]) * 1000.
    sigma_r = np.degrees(np.sqrt(np.diag(cov)[3:]))
    base.update(covariance=cov.tolist(), sigma_t_mm=[round(float(x), 4) for x in sigma_t],
                sigma_r_deg=[round(float(x), 4) for x in sigma_r])
    if sigma_t.max() > GATE['sigma_t_mm'] or sigma_r.max() > GATE['sigma_r_deg']:
        # T_candidate is diagnostic only (not accepted); it lets calibration use every registration.
        return dict(base, reason='weak covariance', T_candidate=(_pose(R, t)).tolist())
    return dict(base, ok=True, T_wrist_part=T.tolist(), reason='registered',
                prior_offset_mm=round(off_mm, 3), prior_offset_deg=round(rot_deg, 3))


# Amendment 13 (development, default off; TRIM_INHAND_DOCK_SELECTION=4l). Dock-only consistency check.
# Policy-side: uses the nominal library prior and fixed seed offsets only, never truth. Accepts a pose only if at
# least min_agree registered fits agree pairwise within agree_mm / agree_deg, and the cluster mean lies inside the
# design creep envelope around the nominal prior (envelope_mm / envelope_deg). GATE values are unchanged.
DOCK_CHECK = dict(agree_mm=3., agree_deg=1.5, min_agree=2, envelope_mm=60., envelope_deg=20.)
# Fixed deterministic seed offsets around the nominal prior, translations in metres: nominal, then +-12.5 mm per wrist axis.
# Not multiples of the 25 mm multi-start grid step inside estimate_in_hand, so the seeds do not share grid planes.
DOCK_SEED_OFFSETS = ((0., 0., 0.), (.0125, 0., 0.), (-.0125, 0., 0.), (0., .0125, 0.), (0., -.0125, 0.), (0., 0., .0125), (0., 0., -.0125))


def dock_seed_priors(prior, offsets=DOCK_SEED_OFFSETS):
    """Nominal prior plus the fixed translation offsets (deterministic)."""
    prior = np.asarray(prior, float)
    out = []
    for dt in offsets:
        P = prior.copy()
        P[:3, 3] = P[:3, 3] + np.asarray(dt, float)
        out.append(P)
    return out


def _pose_close(A, B, check):
    return (np.linalg.norm(A[:3, 3] - B[:3, 3]) * 1000. <= check['agree_mm'] and
            _rot_angle(A[:3, :3].T @ B[:3, :3]) <= check['agree_deg'])


def consistent_pose(regs, nominal, check=DOCK_CHECK):
    """Accept a clique of registered poses (4x4 wrist-to-part) that agree pairwise within agree_mm / agree_deg,
    with at least min_agree members, and whose mean lies inside the creep envelope around the nominal prior.
    Two disjoint agreeing cliques are ambiguous and are not accepted. Otherwise not ok."""
    regs = [np.asarray(T, float) for T in regs]
    nominal = np.asarray(nominal, float)
    n = len(regs)
    close = [[_pose_close(regs[i], regs[j], check) for j in range(n)] for i in range(n)]
    # Greedy clique per anchor: a member joins only if it agrees with every member already in the cluster.
    cliques = []
    for i in range(n):
        members = [i]
        for j in range(n):
            if j != i and all(close[j][m] for m in members):
                members.append(j)
        cliques.append(members)
    cliques.sort(key=len, reverse=True)
    best = cliques[0] if cliques else []
    diag = dict(n_registered=n, cluster=len(best))
    if len(best) < check['min_agree']:
        return dict(ok=False, reason='no consistent registration', **diag)
    # Any agreeing clique of at least min_agree members outside the best one is a competing solution: ambiguous.
    # The remainder is searched with the same greedy rule, so the result does not depend on list order.
    rest = [i for i in range(n) if i not in best]
    rest_best = 0
    for i in rest:
        members = [i]
        for j in rest:
            if j != i and all(close[j][m] for m in members):
                members.append(j)
        rest_best = max(rest_best, len(members))
    if rest_best >= check['min_agree']:
        return dict(ok=False, reason='ambiguous consistent clusters', second_cluster=rest_best, **diag)
    t = np.mean([regs[j][:3, 3] for j in best], axis=0)
    R = Rotation.from_matrix([regs[j][:3, :3] for j in best]).mean().as_matrix()
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t
    off_mm = float(np.linalg.norm(t - nominal[:3, 3]) * 1000.)
    rot_deg = _rot_angle(nominal[:3, :3].T @ R)
    diag.update(envelope_off_mm=round(off_mm, 2), envelope_rot_deg=round(rot_deg, 2))
    if off_mm > check['envelope_mm'] or rot_deg > check['envelope_deg']:
        return dict(ok=False, reason='outside creep envelope', **diag)
    return dict(ok=True, T_wrist_part=T.tolist(), reason='consistent', **diag)


# Amendment 12 (development; dense local refinement, default off: consistent_estimate(dense_refine=True), flag
# TRIM_INHAND_DENSE_REFINE=1 on the carry dock path). Pre-registered rule: NOTES 39ae amendment 12, Q3. Truth-free.
REFINE = dict(thresholds=(.010, .010, .006, .006, .004, .003), iters=30, stop_mm=.02, stop_deg=.005,
              merge_mm=1.0, merge_deg=.5, support_mm=1.0, margin_points=80)


def _mean_T(Ts):
    """Mean of 4x4 poses: mean translation and the scipy rotation mean (as consistent_pose)."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_matrix([t[:3, :3] for t in Ts]).mean().as_matrix()
    T[:3, 3] = np.mean([t[:3, 3] for t in Ts], axis=0)
    return T


def _cliques(regs, check=DOCK_CHECK):
    """Greedy cliques per anchor (the rule of consistent_pose), largest first, duplicates removed (sorted member lists)."""
    n = len(regs)
    close = [[_pose_close(regs[i], regs[j], check) for j in range(n)] for i in range(n)]
    cl = []
    for i in range(n):
        members = [i]
        for j in range(n):
            if j != i and all(close[j][m] for m in members):
                members.append(j)
        cl.append(sorted(members))
    uniq = []
    for c in sorted(cl, key=len, reverse=True):
        if c not in uniq:
            uniq.append(c)
    return uniq


def observed_points(root, cam, depth, joints, prior, path, calibration):
    """Amendment 12: the observed wrist-frame points that estimate_in_hand scores (same construction: depth to points,
    calibrated camera, occluder cull, radius cull about the prior, 4000-point subsample), the dense CAD set and the
    camera centre. Used only by the dense refinement. Returns (V, N, P, c)."""
    h, w = depth.shape
    K = intrinsics((h, w))
    V, N, _tree = _cad(path)
    _model, d = _fk(root, np.asarray(joints, float))
    H = d.body('right_wrist_yaw_link')
    T_world_wrist = _pose(H.xmat.reshape(3, 3), H.xpos)
    T_wrist_cam = np.asarray(calibration['X'], float).copy()
    c = T_wrist_cam[:3, 3]
    v, u = np.mgrid[0:h:2, 0:w:2].reshape(2, -1)
    z = depth[v, u].astype(float)
    ok = np.isfinite(z) & (z > .06) & (z < 2.5)
    v, u, z = v[ok], u[ok], z[ok]
    C = np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])
    P = C @ T_wrist_cam[:3, :3].T + T_wrist_cam[:3, 3]
    occ = _occluders(root, d, _inv(T_world_wrist))
    dist_occ, _ = cKDTree(occ).query(P)
    P = P[dist_occ > OCCLUDER_MM / 1000.]
    radius = float(np.linalg.norm(V, axis=1).max())
    P = P[np.linalg.norm(P - np.asarray(prior, float)[:3, 3], axis=1) < radius + .12]
    if len(P) > 4000:
        P = P[np.linspace(0, len(P) - 1, 4000).astype(int)]
    return V, N, P, c


def refine_dense(V, N, P, c, R, t):
    """Dense point-to-plane ICP from one start (the _icp update, against the dense CAD set) with the shared stop rule:
    stop when one iteration moves the translation by less than stop_mm AND the rotation by less than stop_deg, or after
    iters iterations. Returns (R, t, iterations) or None (fewer than 20 correspondences)."""
    tree = cKDTree(P)
    th = REFINE['thresholds']
    for it in range(REFINE['iters']):
        thr = th[min(it, len(th) - 1)]
        X, Nw = _front(V @ R.T + t, N @ R.T, c)
        if len(X) < 20:
            return None
        dist, j = tree.query(X, distance_upper_bound=thr)
        keep = np.isfinite(dist)
        if keep.sum() < 20:
            return None
        n = Nw[keep]
        Xk = X[keep]
        r = np.einsum('ij,ij->i', n, P[j[keep]] - Xk)
        J = np.column_stack([n, np.cross(Xk - t, n)])
        A = J.T @ J + np.diag([1e-6, 1e-6, 1e-6, 1e-5, 1e-5, 1e-5])
        delta = np.linalg.solve(A, J.T @ r)
        dt = float(np.linalg.norm(delta[:3]) * 1e3)
        dr = float(np.degrees(np.linalg.norm(delta[3:])))
        t = t + delta[:3]
        R = Rotation.from_rotvec(np.clip(delta[3:], -.05, .05)).as_matrix() @ R
        if it >= 1 and dt < REFINE['stop_mm'] and dr < REFINE['stop_deg']:
            return R, t, it + 1
    return R, t, REFINE['iters']


def tight_support(V, N, P, c, R, t):
    """Number of observed points whose nearest front-facing dense CAD sample lies within support_mm."""
    X, _Nw = _front(V @ R.T + t, N @ R.T, c)
    if len(X) < 20:
        return 0
    dist, _ = cKDTree(X).query(P, distance_upper_bound=REFINE['support_mm'] / 1000.)
    return int(np.isfinite(dist).sum())


def refine_clusters(V, N, P, c, starts):
    """Amendment 12 Q3 (truth-free). starts: 4x4 cluster means. Each start is refined on the dense set; refined
    candidates within merge_mm and merge_deg are one solution. One solution is accepted ('single'); two or more are
    chosen by tight-band support n1 only if the winner exceeds the runner-up by margin_points ('picked'), otherwise
    'refused'. A start that gives no candidate (fewer than 20 correspondences) refuses ('start_failed'): it is never
    skipped, so a remaining start cannot stand in for it (amendment 12b Q3e). Returns dict(status, T (4x4 or None),
    margin, merged (list of n1), n_starts)."""
    cands = []
    for M in starts:
        out = refine_dense(V, N, P, c, np.asarray(M, float)[:3, :3], np.asarray(M, float)[:3, 3])
        if out is None:
            return dict(n_starts=len(starts), n_candidates=len(cands), merged_n1=[], status='start_failed', T=None,
                        margin=None)
        R, t, its = out
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = t
        cands.append(dict(T=T, its=its, n1=tight_support(V, N, P, c, R, t)))
    merged = []
    for x in sorted(cands, key=lambda x: -x['n1']):
        same = any(np.linalg.norm(x['T'][:3, 3] - y['T'][:3, 3]) * 1e3 < REFINE['merge_mm'] and
                   _rot_angle(x['T'][:3, :3].T @ y['T'][:3, :3]) < REFINE['merge_deg'] for y in merged)
        if not same:
            merged.append(x)
    base = dict(n_starts=len(starts), n_candidates=len(cands), merged_n1=[x['n1'] for x in merged])
    if not merged:
        return dict(base, status='none', T=None, margin=None)
    if len(merged) == 1:
        return dict(base, status='single', T=merged[0]['T'], margin=None)
    margin = merged[0]['n1'] - merged[1]['n1']
    if margin >= REFINE['margin_points']:
        return dict(base, status='picked', T=merged[0]['T'], margin=margin)
    return dict(base, status='refused', T=None, margin=margin)


def _ambiguity_starts(regs, check=DOCK_CHECK):
    """Amendment 12b Q3a': the best clique of consistent_pose (the same greedy rule and order, all registrations) and the
    greedy cliques formed inside the remainder (the rule of consistent_pose's ambiguity search), each with at least
    min_agree members, duplicates removed. Returns (best, rest_cliques) as sorted index lists. Truth-free."""
    n = len(regs)
    close = [[_pose_close(regs[i], regs[j], check) for j in range(n)] for i in range(n)]
    cliques = []
    for i in range(n):
        members = [i]
        for j in range(n):
            if j != i and all(close[j][m] for m in members):
                members.append(j)
        cliques.append(members)
    cliques.sort(key=len, reverse=True)
    best = cliques[0] if cliques else []
    rest = [i for i in range(n) if i not in best]
    rest_cliques = []
    for i in rest:
        members = [i]
        for j in rest:
            if j != i and all(close[j][m] for m in members):
                members.append(j)
        s = sorted(members)
        if len(s) >= check['min_agree'] and s not in rest_cliques:
            rest_cliques.append(s)
    return sorted(best), rest_cliques


def finite_or_none(x):
    """Non-finite values (inf residual of a refused frame) are logged as None: the dock record is strict JSON."""
    if x is None:
        return None
    if isinstance(x, (list, tuple)):
        return [finite_or_none(v) for v in x]
    return float(x) if np.isfinite(x) else None


def _registration_log(recs, regs_idx, cl, age_s):
    """Per-seed registration record (logging only; never read by a decision). cluster = rank of the largest clique that
    holds the seed (0 is the largest), or None."""
    label = {}
    for rank, members in enumerate(cl):
        for m in members:
            label.setdefault(m, rank)
    out = []
    for i, r in enumerate(recs):
        pos = regs_idx.get(i)
        T = r.get('T_wrist_part') if (r.get('ok') and pos is not None) else None
        out.append(dict(seed=i, ok=bool(r.get('ok')) and T is not None, reason=r.get('reason'), inliers=r.get('inliers'),
                        inlier_fraction=finite_or_none(r.get('inlier_fraction')), residual_mm=finite_or_none(r.get('residual_mm')),
                        sigma_t_mm=finite_or_none(r.get('sigma_t_mm')), sigma_r_deg=finite_or_none(r.get('sigma_r_deg')),
                        pose=None if T is None else np.asarray(T, float).round(6).tolist(),
                        cluster=None if pos is None else label.get(pos), frame_age_s=round(float(age_s), 6)))
    return out


def _dense_refine_ambiguous(root, cam, depth, joints, prior, path, age_s, calibration, selection, check, regs, res):
    """Amendment 12 dense refinement of an ambiguous dock result (see consistent_estimate). The starts are the best
    clique and the disjoint rest cliques (amendment 12b Q3a'). Returns the updated result."""
    best, rest_cliques = _ambiguity_starts(regs, check)
    starts = [_mean_T([regs[j] for j in best])] + [_mean_T([regs[j] for j in c]) for c in rest_cliques]
    V, N, P, c = observed_points(root, cam, depth, joints, prior, path, calibration)
    ref = refine_clusters(V, N, P, c, starts)
    res['refinement'] = {k: v for k, v in ref.items() if k != 'T'}
    if ref['status'] in ('single', 'picked'):
        # The rule's pose is the one accepted. The registration only gates it: it must be ok and agree with the rule's
        # pose within the merge tolerance, otherwise a different local minimum could be accepted in its place.
        acc = estimate_in_hand(root, cam, depth, joints, ref['T'], path, age_s, calibration=calibration,
                               selection=selection, fast=True)
        agree = acc.get('T_wrist_part') is not None and (
            np.linalg.norm(np.asarray(acc['T_wrist_part'], float)[:3, 3] - ref['T'][:3, 3]) * 1e3 < REFINE['merge_mm'] and
            _rot_angle(np.asarray(acc['T_wrist_part'], float)[:3, :3].T @ ref['T'][:3, :3]) < REFINE['merge_deg'])
        if acc.get('ok') and agree:
            T = np.asarray(ref['T'], float)
            off_mm = float(np.linalg.norm(T[:3, 3] - prior[:3, 3]) * 1000.)
            rot_deg = _rot_angle(prior[:3, :3].T @ T[:3, :3])
            res['envelope_off_mm'] = round(off_mm, 2)
            res['envelope_rot_deg'] = round(rot_deg, 2)
            if off_mm > check['envelope_mm'] or rot_deg > check['envelope_deg']:
                res.update(ok=False, reason='outside creep envelope')
            else:
                res.update(ok=True, T_wrist_part=T.tolist(), reason='consistent (dense refinement)')
        else:
            # not ok: the registration's own reason; ok but disagreeing with the rule's pose: a distinct reason
            res['refinement']['registration'] = (acc.get('reason') if not acc.get('ok')
                                                 else 'registration disagrees with the rule pose')
    return res


def consistent_estimate(root, cam, depth, joints, prior, path, age_s, calibration=None, selection='4l', seeds=None,
                        check=DOCK_CHECK, dense_refine=False):
    """Dock in-hand estimate with the consistency check: one registration per seed (selection as given, GATE unchanged),
    then consistent_pose. seeds defaults to the fixed offsets around the nominal prior.

    dense_refine (Amendment 12, default off): when the result is 'ambiguous consistent clusters', the best clique and the
    disjoint rest cliques are refined on the dense set (refine_clusters). A single solution, or a winner by the tight-band
    margin, is registered again with estimate_in_hand (all GATE checks) and must pass the creep envelope; otherwise the
    ambiguous refusal stands. Any error in the refinement refuses. The per-seed registrations are returned under
    'registrations' (logging only; a logging error is recorded under 'registration_log_error', never raised)."""
    prior = np.asarray(prior, float)
    seeds = dock_seed_priors(prior) if seeds is None else seeds
    recs = []
    regs, regs_idx = [], {}
    for i, P in enumerate(seeds):
        r = estimate_in_hand(root, cam, depth, joints, P, path, age_s, calibration=calibration, selection=selection, fast=True)
        recs.append(r)
        if r.get('ok') and r.get('T_wrist_part') is not None:
            regs_idx[i] = len(regs)
            regs.append(np.asarray(r['T_wrist_part'], float))
    res = consistent_pose(regs, prior, check)
    try:
        cl = _cliques(regs, check) if regs else []
        res['registrations'] = _registration_log(recs, regs_idx, cl, age_s)
    except Exception as exc:          # logging only: recorded, never raised
        res['registrations'] = []
        res['registration_log_error'] = str(exc)[:200]
    if (dense_refine and not res.get('ok') and res.get('reason') == 'ambiguous consistent clusters'
            and calibration is not None):
        try:
            res = _dense_refine_ambiguous(root, cam, depth, joints, prior, path, age_s, calibration, selection, check,
                                          regs, res)
        except Exception as exc:      # a refinement error refuses, it does not crash the dock step
            res.update(ok=False, reason='ambiguous consistent clusters')
            res['refinement'] = dict(status='error', error=str(exc)[:200])
    return res
