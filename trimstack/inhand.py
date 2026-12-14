"""Policy-side estimate of the held part pose in the right-wrist frame (Amendment 4).

Inputs allowed: 43 joint encoders (through approach.xml kinematics with the base at identity,
which cancels in every wrist-to-camera and wrist-to-part relation), one depth frame from the
configured camera, the grasp-library prior (inverse of the candidate T_part_hand), the public
CAD and the frame age. Not used: base pose, part pose, contacts, segmentation, simulator IDs.

Method: back-project depth, remove points within a few millimetres of any robot mesh placed by
encoder FK (hand and arm occluders included), restrict to a region around the prior, then
point-to-plane registration of the CAD from a coarse multi-start grid around the prior.
Accepted only with a bounded covariance at the part origin, a unique fit and sufficient CAD
coverage. Refusal reasons are returned; nothing is substituted.
"""
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .vision import _kinematics, _cad, intrinsics

CAMERAS = ('g1_head_rgb', 'wrist_cam')
GATE = dict(points=150, inliers=60, residual_mm=2.5, sigma_t_mm=2.5, sigma_r_deg=1.5,
            explained=.5, prior_mm=120., prior_deg=40., ambiguity_mm=5., ambiguity_deg=3.)
OCCLUDER_MM = 12.
MAX_AGE_S = .150


def refused(cam, reason):
    """Same record layout as a registration attempt, used when no estimate is attempted."""
    return dict(ok=False, camera=cam, T_wrist_part=None, reason=reason, sigma_t_mm=None, sigma_r_deg=None,
                covariance=None, inliers=0, coverage=0., residual_mm=None, points=0, starts=0)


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


def _occluders(model, d, wrist_T_inv):
    """Robot mesh surface vertices, expressed in the wrist frame, from encoder FK only."""
    pts = []
    for g in range(model.ngeom):
        if model.geom_type[g] != mj.mjtGeom.mjGEOM_MESH:
            continue
        mid = model.geom_dataid[g]
        va, vn = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
        v = model.mesh_vert[va:va + vn]
        pts.append(v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
    X = np.vstack(pts)
    if len(X) > 60000:
        X = X[np.linspace(0, len(X) - 1, 60000).astype(int)]
    return X @ wrist_T_inv[:3, :3].T + wrist_T_inv[:3, 3]


def _rot_angle(R):
    return float(np.degrees(np.linalg.norm(Rotation.from_matrix(R).as_rotvec())))


def _icp(Vs, Ns, tree, P, R, t, iters, thresholds):
    for it in range(iters):
        thr = thresholds[min(it, len(thresholds) - 1)]
        X = Vs @ R.T + t
        Nw = Ns @ R.T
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


def _score(Vs, tree, R, t, thr=.003):
    dist, _ = tree.query(Vs @ R.T + t, distance_upper_bound=thr)
    return int(np.isfinite(dist).sum())


def estimate_in_hand(root, cam, depth, joints, prior, path, age_s):
    """Return one in-hand estimate. prior is T_wrist_part from the grasp library (4x4)."""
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
    h, w = depth.shape
    K = intrinsics((h, w))
    V, N, _ = _cad(path)
    radius = float(np.linalg.norm(V, axis=1).max())
    # Depth to wrist-frame points, stride 2 to bound CPU time.
    v, u = np.mgrid[0:h:2, 0:w:2].reshape(2, -1)
    z = depth[v, u].astype(float)
    ok = np.isfinite(z) & (z > .06) & (z < 2.5)
    v, u, z = v[ok], u[ok], z[ok]
    C = np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])
    P = C @ T_wrist_cam[:3, :3].T + T_wrist_cam[:3, 3]
    # Robot occluders by FK, then the prior region.
    occ = _occluders(model, d, _inv(T_world_wrist))
    occ_tree = cKDTree(occ)
    dist_occ, _ = occ_tree.query(P)
    P = P[dist_occ > OCCLUDER_MM / 1000.]
    t0 = prior[:3, 3]
    P = P[np.linalg.norm(P - t0, axis=1) < radius + .12]
    base['points'] = int(len(P))
    if len(P) < GATE['points']:
        return dict(base, reason='no visible surface')
    if len(P) > 4000:
        P = P[np.linspace(0, len(P) - 1, 4000).astype(int)]
    tree = cKDTree(P)
    Vs_all, Ns_all = V, N
    sel = np.linspace(0, len(V) - 1, 800).astype(int)
    Vs, Ns = Vs_all[sel], Ns_all[sel]
    # Coarse multi-start grid around the prior. The score ranks starts; ICP refines the best 12.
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
    scores = np.array([_score(Vs, tree, R0, t1) for R0, t1 in starts])
    order = np.argsort(-scores)[:24]
    fits = []
    for i in order:
        R0, t1 = starts[i]
        R1, t2 = _icp(Vs, Ns, tree, P, R0, t1, 12, [.010, .010, .006, .006, .004, .003])
        fits.append((_score(Vs, tree, R1, t2), R1, t2))
    fits.sort(key=lambda f: -f[0])
    best_n, R, t = fits[0]
    R, t = _icp(Vs, Ns, tree, P, R, t, 20, [.003])
    best_n = _score(Vs, tree, R, t)
    base['starts'] = len(starts)
    base['inliers'] = int(best_n)
    if best_n < GATE['inliers']:
        return dict(base, reason='weak CAD match')
    # Second, distinct local minimum with almost the same support means the view is ambiguous.
    for n2, R2, t2 in fits[1:]:
        if n2 >= .95 * best_n and (np.linalg.norm(t2 - t) * 1000 > GATE['ambiguity_mm'] or
                                    _rot_angle(R2.T @ R) > GATE['ambiguity_deg']):
            return dict(base, reason='ambiguous fit')
    # Residual and covariance at the part origin (the parameterisation origin is the body origin).
    X = Vs @ R.T + t
    dist, j = tree.query(X)
    keep = dist < .003
    Nw = Ns @ R.T
    n = Nw[keep]
    r = np.einsum('ij,ij->i', n, P[j[keep]] - X[keep])
    J = np.column_stack([n, np.cross(X[keep] - t, n)])
    rms_mm = float(np.sqrt(np.mean(r ** 2)) * 1000.)
    base['residual_mm'] = round(rms_mm, 4)
    base['coverage'] = round(float(keep.mean()), 4)
    # Fraction of observed in-region points explained by the posed CAD (precision of the fit).
    explained = float((cKDTree(X).query(P, distance_upper_bound=.02)[0] < np.inf).mean())
    base['explained'] = round(explained, 4)
    if rms_mm > GATE['residual_mm']:
        return dict(base, reason='residual too large')
    T = _pose(R, t)
    off_mm = float(np.linalg.norm(t - t0) * 1000.)
    rot_deg = _rot_angle(prior[:3, :3].T @ R)
    if off_mm > GATE['prior_mm'] or rot_deg > GATE['prior_deg']:
        return dict(base, reason='far from grasp prior', prior_offset_mm=round(off_mm, 2),
                    prior_offset_deg=round(rot_deg, 2))
    info = J.T @ J + np.diag([1e-9] * 6)
    cov = (np.mean(r ** 2)) * np.linalg.inv(info)
    sigma_t = np.sqrt(np.diag(cov)[:3]) * 1000.
    sigma_r = np.degrees(np.sqrt(np.diag(cov)[3:]))
    base.update(covariance=cov.tolist(), sigma_t_mm=[round(float(x), 4) for x in sigma_t],
                sigma_r_deg=[round(float(x), 4) for x in sigma_r])
    if sigma_t.max() > GATE['sigma_t_mm'] or sigma_r.max() > GATE['sigma_r_deg']:
        return dict(base, reason='weak covariance')
    if explained < GATE['explained']:
        return dict(base, reason='low explanation')
    return dict(base, ok=True, T_wrist_part=T.tolist(), reason='registered',
                prior_offset_mm=round(off_mm, 3), prior_offset_deg=round(rot_deg, 3))
