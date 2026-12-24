"""Held part from one wrist depth image: dense local fit with a known start (default OFF, TRIM_WRIST_FIT=1).

Additive module: only the helper wrist_fit_bg.py calls it, and inhand.py is used unchanged. Two entry points of WristFit:

  walk_end(...)       at the end of the walk, no earlier estimate of this carry is needed
  waiting_point(...)  in front of the slot, starts from the last accepted pose of the same carry

WHY  consistent_estimate refuses good pictures: its final fit uses 800 CAD samples and stops at different places for
different seeds, so the seeds disagree. Here all image points (every 4th pixel, about 3600) are fitted to the full CAD.

START AT THE WALK END, WITHOUT TRUTH  One global registration (inhand.estimate_in_hand, selection '4l', fast) from the grasp
library pose. If it is accepted, the dense fit starts from it. Only if the registration or the fit is refused, the other six
DOCK_SEED_OFFSETS (+-12.5 mm along each wrist axis) are registered as well; among all accepted registrations that were not
tried yet, the one with the smallest dense depth residual is the start of a second and last fit.

THE FIT
  1 segmentation of inhand.py: valid depth, mask of the whole robot (12 to 50 mm, MASK), ball around the start pose
  2 19 starts (0; +-12, +-24 mm along x, y, z; +-4 deg about x, y, z), 300 points, every 12th CAD sample; 8 go on after 3 steps
  3 the best (at most 4) distinct fits with all points against the full CAD, point-to-plane, until they stand still
  4 the smallest dense residual (inhand.dense_residual_fast) is the result
REFUSED IF  the frame is older than 0.15 s; the depth image is not 540x960 floating point; joints or start pose are missing or not
finite; the limits of inhand.GATE; a second pose (4 mm at the part front or 1.5 deg away) fits nearly as well (SECOND); dense residual
above RES_MAX_MM; the camera sees through the fitted part (THROUGH_MAX); something other than the right hand, wrist and elbow covers more
than HIDDEN_MAX of it, or fewer than HIDDEN_N of its pixels are in view, or more than BLIND_MAX of them have no depth; three thirds of the
points do not agree; 60 mm / 20 deg from the library pose; the part front is MOVE_MM or MOVE_DEG away from the start pose. Errors in the
calculation are refusals too.

MOVEMENT LIMIT 35 mm / 6 deg (first draft: 25 mm / 4 deg)  The part moves in the hand between the walk end and the waiting point. In
walk 21 (development) the true movement of the part front reached 21.9 mm / 3.2 deg, and the fit ended up to 25.9 mm / 3.84 deg from
its start pose, which had an error of its own. The first limit would have refused these good pictures. The new limit was set from
walk 21, before walks 22-26 were tested. In walk_end the start pose is the registration, so there the limit bounds its error.

VALID FOR  S15 / part1, simulation, one hand camera. Conditions and limits (errors at the middle of the part's front end face):
  * CAMERA MOUNT: after the calibration it may shift by at most 1 mm / 0.1 deg per axis. Tested on top of the calibration in use, which is
    itself 2.1 mm / 0.16 deg off (against the wrist model approach.xml): 0 of 135 accepted poses above 5 mm, at most 3.4 mm. With
    2 mm / 0.5 deg 112 of 300 were above 5 mm (at most 7.9 mm; 9.1 mm in another set of 72). A mount error is NOT visible in the
    picture and is never refused. The same holds for a wrong depth scale.
  * ONE PART: scope of Amendment 10 (validation/december/STUDY_PLAN.md), one short trim per opening. A second identical part 12 to 20 mm
    beside the held one was accepted 10 to 21 mm wrong in 3 of 12 rendered positions. If the held part is gone and another one is within
    30 mm, waiting_point accepted 9 of 12 and walk_end 10 of 12, all wrong: this fit does not replace the check that the part is still
    in the hand. In the plant D01 to D12 take a leaning left/right pair; the second part of a pair next to its standing partner is
    untested.
  * NEIGHBOURS in the next openings (target rack leaning 8 and 16 deg, source rack; smallest free gap 11 mm, measured in walks 21
    and 22 only): 0 of 192 above 5 mm, at most 3.6 mm, all with the 1 mm / 0.1 deg mount error (development frames).
  * The camera sees the rear part of the piece, not its front end. A bent part would not be noticed.
  * COVERED PART: up to 2026-12-23 the mask held just the right hand, wrist and elbow and nothing checked for cover. In a composed scene the
    own right shoulder then hid 42 to 53 % of the part and 3 of 163 poses were accepted 23 to 24 mm wrong (39 refused). Now all 163 are
    refused, also with the mask reduced to the old one, so by the guard alone. THE PRICE: such an arm posture gives no pose at all, although
    most of its poses were right before (two scenes of this walk, 254 pictures: 215 accepted, 212 of them at most 2.2 mm wrong; now none).
    Avoid it. In the other 4026 repeated pictures nothing changed.
    Test with unknown surfaces painted 4 to 25 mm in front of the part, 1008 pictures, errors without the camera mount error: without the
    guard 2 of 567 accepted poses more than 5 mm wrong (at 15 and 21 % cover); with it 0 of 109 (shows only: below 2.7 % with 95 %),
    largest 4.5 mm. Usual pictures: 0.3 % cover at most.
    NOT noticed by the guard: (a) a surface less than HIDDEN_M in front of the part AS FITTED. If the fit settles on a foreign surface, the
    guard measures from there and sees little cover: 115 poses of the test were more than 5 mm wrong with less than 5 % measured and more
    than 20 % true cover. All were refused by other limits, 27 of the 134 with little measured cover only by RES_MAX_MM
    (their smallest residual 0.67 mm against the limit 0.60). (b) Anything within
    12 mm of the right hand, wrist or elbow. (c) Up to 10 % more of the part than usual without depth (BLIND_MAX).
"""
import os
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from . import inhand as ih

FLAG = 'TRIM_WRIST_FIT'
IMAGE = (540, 960)
STRIDE, N_COARSE, KEEP = 4, 300, 4
SAME_MM, SAME_DEG, SECOND = 4., 1.5, 1.15
RES_MAX_MM, THROUGH_MAX, THROUGH_M = .60, .02, .010
ENV_MM, ENV_DEG, MOVE_MM, MOVE_DEG = 60., 20., 35., 6.
T_OFF, R_OFF_DEG = (.012, .024), 4.
COARSE = (.025, .020, .016, .012, .010, .008, .006, .005, .004, .004)
FULL = (.006, .004) + (.003,) * 10
THIRD = (.003,) * 4
FRONT_PART1 = (0.4515807032585144 / 2, 0., 0.)      # middle of the +x end face of the centred part1 CAD
HAND = ('right_wrist', 'right_hand', 'right_elbow')      # always between camera and part; every other link there is an obstacle
# Mask of the whole robot, m per link name (first match). Needed for joint zero errors of 0.005 rad on every joint, all in the worst direction,
# plus a camera mount error of 2 mm / 0.5 deg per axis: hand, wrist, elbow 9 mm; shoulder 13; torso, waist, head 25; left arm 37. The distance is
# measured to surface samples; a surface point lies up to 8 mm sideways from the nearest one. Hand and elbow then need
# up to 12.04 mm in the worst case, so they have no reserve; the others have. A leak at the elbow counts
# as cover, and refuses above HIDDEN_MAX.
MASK = (('right_wrist', .012), ('right_hand', .012), ('right_elbow', .012), ('right_shoulder', .020),
        ('torso', .030), ('waist', .030), ('head', .030), ('pelvis', .050), ('left_', .050), ('right_hip', .050), ('right_knee', .050), ('right_ankle', .050))
HIDDEN_M, ON_PART_M = .006, .004                          # guard: nearer than the part by this much; lies on the part itself
HIDDEN_MAX, HIDDEN_N, BLIND_MAX = .05, 1500, .15          # largest covered share; fewest pixels it rests on (usual: 2600 or more); largest
                                                          # share without depth (usual: .05)


def enabled():
    return os.environ.get(FLAG, '0') == '1'


def _no(reason, **more):
    return dict(more, ok=False, reason=reason, T_wrist_part=None)


def _angle(A, B):
    return float(np.degrees(np.arccos(np.clip((np.trace(A.T @ B) - 1) / 2, -1, 1))))


def _array(x):
    """x as a float array, or an empty one if that is not possible."""
    try:
        return np.asarray(x, float)
    except (TypeError, ValueError):
        return np.zeros(0)


def _is_pose(T):
    return (T.shape == (4, 4) and np.isfinite(T).all() and np.abs(T[:3, :3].T @ T[:3, :3] - np.eye(3)).max() <= 1e-4
            and np.linalg.det(T[:3, :3]) > 0 and np.abs(T[3] - (0, 0, 0, 1)).max() <= 1e-6)


class WristFit:
    """root: wrist model of the run; path: CAD of the held part; calibration: dict(X, cov); prior: T_wrist_part of the grasp library."""

    def __init__(self, root, path, calibration, prior, front=FRONT_PART1):
        self.root, self.path = root, path
        self.prior, self.front = _array(prior), np.asarray(front, float)
        self.cal = dict(X=_array(calibration['X']), cov=_array(calibration['cov']))
        if not _is_pose(self.prior):
            raise ValueError('library pose invalid')
        if not _is_pose(self.cal['X']) or self.cal['cov'].shape != (6, 6) or not np.isfinite(self.cal['cov']).all():
            raise ValueError('camera calibration invalid')
        self.V, self.N, self.tree = ih._cad(path)
        self.NV = np.einsum('ij,ij->i', self.N, self.V)
        self.Vc, self.Nc = self.V[::12], self.N[::12]
        self.treec = cKDTree(self.Vc)
        s = np.linspace(0, len(self.V) - 1, 1500).astype(int)
        self.Vs, self.Ns = self.V[s], self.N[s]
        self.radius = float(np.linalg.norm(self.V, axis=1).max())
        gid, pts = ih._mesh_samples(str(Path(root).resolve()))
        m = ih._kinematics(str(Path(root).resolve()))
        self.links, self.margin, self.hand = [], {}, set()
        for g in np.unique(gid):
            name = m.body(m.geom_bodyid[g]).name
            margin = next((x for k, x in MASK if name.startswith(k)), None)
            if margin is not None:
                p = pts[gid == g]
                c = p.mean(0)
                self.links.append((int(g), cKDTree(p), c, float(np.linalg.norm(p - c, axis=1).max())))
                self.margin[int(g)] = margin
                if name.startswith(HAND):
                    self.hand.add(int(g))
        o = ([np.zeros(6)] + [np.r_[q * a * e, 0, 0, 0] for a in T_OFF for e in np.eye(3) for q in (1, -1)]
             + [np.r_[0, 0, 0, q * np.radians(R_OFF_DEG) * e] for e in np.eye(3) for q in (1, -1)])
        self.off_t = np.array([x[:3] for x in o])
        self.off_R = Rotation.from_rotvec(np.array([x[3:] for x in o])).as_matrix()

    # ---- entry points ------------------------------------------------------------------------------------------------
    def walk_end(self, depth, joints, age_s):
        """Estimate at the end of the walk. Also returns start (the registration behind the result, None if none was accepted),
        registrations (accepted, tried) and first_reason (why the first try was refused, None if it was accepted)."""
        extra = dict(start=None, registrations=(0, 0), first_reason=None)
        why = self._bad_input(depth, joints, self.prior, age_s)
        if why:
            return _no(why, **extra)
        joints, seeds = np.asarray(joints, float), ih.dock_seed_priors(self.prior)
        regs = [self._register(depth, joints, seeds[0], age_s)]
        if regs[0]['ok']:
            first = self._fit(depth, joints, regs[0]['T_wrist_part'])
            if first['ok']:
                return dict(first, start='library pose', registrations=(1, 1), first_reason=None)
        else:
            first = _no('registration: ' + regs[0]['reason'])
        regs += [self._register(depth, joints, s, age_s) for s in seeds[1:]]
        n = (sum(bool(r['ok']) for r in regs), len(regs))
        residual = {i: r.get('selected_dense_residual_mm') for i, r in enumerate(regs) if i and r['ok']}        # number 0 was tried
        residual = {i: x for i, x in residual.items() if x is not None and np.isfinite(x)}
        if not residual:
            return dict(first, start='library pose' if regs[0]['ok'] else None, registrations=n, first_reason=first['reason'])
        i = min(residual, key=residual.get)
        return dict(self._fit(depth, joints, regs[i]['T_wrist_part']), start='seed %d' % i, registrations=n, first_reason=first['reason'])

    def waiting_point(self, depth, joints, last, age_s):
        """Estimate in front of the slot. last: the last ACCEPTED T_wrist_part of this carry (4x4), never a refused candidate."""
        why = self._bad_input(depth, joints, last, age_s)
        return _no(why) if why else self._fit(depth, np.asarray(joints, float), last)

    # ---- checks and registration -------------------------------------------------------------------------------------
    @staticmethod
    def _bad_input(depth, joints, pose, age_s):
        if not enabled():
            return FLAG + ' is off'
        age = _array(age_s)
        if age.shape != () or not 0 <= age <= ih.MAX_AGE_S:         # False for NaN
            return 'stale frame'
        if not isinstance(depth, np.ndarray) or depth.shape != IMAGE or depth.dtype.kind != 'f':
            return 'depth image invalid'
        j = _array(joints)
        if j.shape != (43,) or not np.isfinite(j).all():
            return 'joint values missing'
        if pose is None:
            return 'no earlier estimate'
        return None if _is_pose(_array(pose)) else 'start pose invalid'

    def _register(self, depth, joints, prior, age_s):
        try:
            return ih.estimate_in_hand(self.root, 'wrist_cam', depth, joints, prior, self.path, age_s, calibration=self.cal,
                                       selection='4l', fast=True)
        except (np.linalg.LinAlgError, ValueError, ArithmeticError) as e:
            return _no('numerical failure: ' + type(e).__name__)

    def _fit(self, depth, joints, start):
        try:
            return self._estimate(depth, joints, np.asarray(start, float))
        except (np.linalg.LinAlgError, ValueError, ArithmeticError) as e:
            return _no('numerical failure: ' + type(e).__name__)

    # ---- the fit -----------------------------------------------------------------------------------------------------
    def _cloud(self, depth, joints, center):
        """Image points in the wrist frame without the robot, near the start pose; and the camera position."""
        _, d = ih._fk(self.root, joints)
        H = d.body('right_wrist_yaw_link')
        Rw, pw = H.xmat.reshape(3, 3), H.xpos
        X = self.cal['X']
        h, w = depth.shape
        K = ih.intrinsics((h, w))
        v, u = np.mgrid[0:h:STRIDE, 0:w:STRIDE].reshape(2, -1)
        z = depth[v, u].astype(float)
        ok = np.isfinite(z) & (z > .06) & (z < 2.5)
        v, u, z = v[ok], u[ok], z[ok]
        P = np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z]) @ X[:3, :3].T + X[:3, 3]
        P = P[np.linalg.norm(P - center, axis=1) < self.radius + .12]
        keep = np.ones(len(P), bool)
        W = P @ Rw.T + pw
        for link in self.links:
            keep[keep] = ~self._on_link(W[keep], link, d)
        return P[keep], X[:3, 3]

    def _on_link(self, W, link, d):
        """True for world points within the mask margin of one robot link."""
        g, tree, c, r = link
        x, on = self.margin[g], np.zeros(len(W), bool)
        L = (W - d.geom_xpos[g]) @ d.geom_xmat[g].reshape(3, 3)
        near = np.nonzero(np.linalg.norm(L - c, axis=1) < r + x)[0]
        if len(near):
            on[near] = tree.query(L[near], distance_upper_bound=x)[0] <= x
        return on

    def _refine(self, P, R, t, c, bands, coarse=False, prune=None, k=4):
        """All starts at once: image point to the nearest camera-facing CAD sample, point-to-plane, Huber 1 mm, small damping."""
        S = len(R)
        tree, VV, NN = (self.treec, self.Vc, self.Nc) if coarse else (self.tree, self.V, self.N)
        cost = None
        for it, th in enumerate(bands):
            if prune and it == prune[0]:
                o = np.argsort(cost)[:prune[1]]
                R, t, S = R[o], t[o], len(o)
            Pc = np.einsum('spj,sjk->spk', P[None] - t[:, None], R)
            cc = np.einsum('sj,sjk->sk', c - t, R)
            dist, idx = tree.query(Pc.reshape(-1, 3), k=k, distance_upper_bound=th)
            dist, idx = dist.reshape(S, -1, k), idx.reshape(S, -1, k)
            fin = np.isfinite(dist)
            safe = np.where(fin, idx, 0)
            facing = fin & (np.einsum('spkj,spkj->spk', NN[safe], cc[:, None, None] - VV[safe]) > 0)
            has = facing.any(2)
            j = np.take_along_axis(safe, facing.argmax(2)[..., None], 2)[..., 0]
            n, v = NN[j], VV[j]
            r = np.einsum('spj,spj->sp', n, Pc - v)
            a = np.abs(r)
            w = has * np.minimum(1., .001 / np.maximum(a, 1e-9))
            cost = np.where(has, np.minimum(a, .010), .010).mean(1)
            J = np.concatenate([n, np.cross(v, n)], 2)
            A = np.einsum('spi,sp,spj->sij', J, w, J) + np.diag([1e-6] * 3 + [1e-5] * 3)
            dx = np.linalg.solve(A, np.einsum('spi,sp,sp->si', J, w, r)[..., None])[..., 0]
            t = t + np.einsum('sij,sj->si', R, np.clip(dx[:, :3], -.02, .02))
            R = R @ Rotation.from_rotvec(np.clip(dx[:, 3:], -.05, .05)).as_matrix()
            if not coarse and th <= .003 and np.abs(dx[:, :3]).max() < 2e-5 and np.abs(dx[:, 3:]).max() < 1e-4:
                break
        return R, t

    def _residual_mm(self, P, R, t, c):
        return ih.dense_residual_fast(self.V, self.N, self.NV, self.tree, P, R, t, c)[0] * 1e3

    def _seen_through(self, depth, R, t):
        """Share of camera-side CAD samples whose pixel measures a surface more than THROUGH_M behind them."""
        X = self.cal['X']
        x = self.Vs @ R.T + t
        f = np.einsum('ij,ij->i', self.Ns @ R.T, X[:3, 3] - x) > 0
        q = (x[f] - X[:3, 3]) @ X[:3, :3]
        h, w = depth.shape
        K = ih.intrinsics((h, w))
        q = q[q[:, 2] > .03]
        u = np.round(q[:, 0] / q[:, 2] * K[0, 0] + K[0, 2]).astype(int)
        v = np.round(q[:, 1] / q[:, 2] * K[1, 1] + K[1, 2]).astype(int)
        ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        m, z = depth[v[ok], u[ok]], q[ok, 2]
        val = np.isfinite(m) & (m > .06)
        return float((m[val] > z[val] + THROUGH_M).mean()) if val.any() else 1.

    def _hidden(self, depth, joints, R, t):
        """GUARD that does not rely on the robot mask: (share of the part area turned to the camera that something else covers, pixels
        counted, share of its pixels without depth). Every pixel hit by a camera-side CAD sample is compared with the depth image; covered = a
        surface more than HIDDEN_M in front of the part. Left out: the part's own surface and the right hand, wrist and elbow, which always
        cover some of it. Everything else counts, known (own shoulder, left hand) or unknown."""
        X = self.cal['X']
        x = self.V @ R.T + t
        q = (x[np.einsum('ij,ij->i', self.N @ R.T, X[:3, 3] - x) > 0] - X[:3, 3]) @ X[:3, :3]
        h, w = depth.shape
        K = ih.intrinsics((h, w))
        q = q[q[:, 2] > .03]
        u = np.round(q[:, 0] / q[:, 2] * K[0, 0] + K[0, 2]).astype(int)
        v = np.round(q[:, 1] / q[:, 2] * K[1, 1] + K[1, 2]).astype(int)
        ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        u, v, z = u[ok], v[ok], q[ok, 2]
        near = np.lexsort((z, v * w + u))                                   # per pixel the sample nearest to the camera
        near = near[np.unique((v * w + u)[near], return_index=True)[1]]
        u, v, z = u[near], v[near], z[near]
        m = depth[v, u].astype(float)
        ok = np.isfinite(m) & (m > .03)
        if not ok.any():
            return 1., 0, 1.
        blind = float(1. - ok.mean())
        u, v, z, m = u[ok], v[ok], z[ok], m[ok]
        f = np.nonzero(m < z - HIDDEN_M)[0]
        if not len(f):
            return 0., len(m), blind
        P = np.column_stack([(u[f] - K[0, 2]) * m[f] / K[0, 0], (v[f] - K[1, 2]) * m[f] / K[1, 1], m[f]]) @ X[:3, :3].T + X[:3, 3]
        own = self.tree.query((P - t) @ R, distance_upper_bound=ON_PART_M)[0] <= ON_PART_M
        _, d = ih._fk(self.root, joints)
        H = d.body('right_wrist_yaw_link')
        W = P @ H.xmat.reshape(3, 3).T + H.xpos
        for link in self.links:
            if link[0] in self.hand:
                k = np.nonzero(~own)[0]
                own[k] = self._on_link(W[k], link, d)
        n = len(m) - int(own.sum())
        return (float((~own).sum() / n) if n else 1.), n, blind

    def _gate(self, P, c, R, t):
        """The limits of inhand.estimate_in_hand on the chosen pose (its own ambiguity test is replaced by the second-pose test)."""
        G = ih.GATE
        dist, gk, nfront = ih._match_fast(self.V, self.N, self.NV, self.tree, P, R, t, c, .010)
        if nfront < 20:
            return dict(ok=False, reason='weak CAD match')
        band = np.isfinite(dist)
        rb = np.einsum('ij,ij->i', self.N[gk[band]] @ R.T, P[band] - (self.V[gk[band]] @ R.T + t))
        scale = float(1.4826 * np.median(np.abs(rb)) * 1000.) if band.any() else np.inf
        inl = dist < .003
        n = int(inl.sum())
        out = dict(ok=False, inliers=n, inlier_fraction=round(n / max(len(P), 1), 4), residual_mm=round(scale, 4))
        if n < G['inliers']:
            return dict(out, reason='weak CAD match')
        if out['inlier_fraction'] < G['inlier_fraction']:
            return dict(out, reason='low explanation')
        if scale > G['residual_mm']:
            return dict(out, reason='residual too large')
        if np.linalg.norm(t - self.prior[:3, 3]) * 1000. > G['prior_mm'] or ih._rot_angle(self.prior[:3, :3].T @ R) > G['prior_deg']:
            return dict(out, reason='far from grasp prior')
        n_in, X_in = self.N[gk[inl]] @ R.T, self.V[gk[inl]] @ R.T + t
        J = np.column_stack([n_in, np.cross(X_in - t, n_in)])
        s2 = (scale / 1000.) ** 2 + (ih.MODEL_FLOOR_MM / 1000.) ** 2
        cov = ih.CORR_FACTOR * s2 * np.linalg.inv(J.T @ J + np.diag([1e-9] * 6)) + ih.extrinsic_covariance(t, c, self.cal['cov'])
        st, sr = np.sqrt(np.diag(cov)[:3]) * 1000., np.degrees(np.sqrt(np.diag(cov)[3:]))
        out.update(sigma_t_mm=st.round(4).tolist(), sigma_r_deg=sr.round(4).tolist(), covariance=cov.tolist())
        if not (st.max() <= G['sigma_t_mm'] and sr.max() <= G['sigma_r_deg']):       # refuses NaN
            return dict(out, reason='weak covariance')
        return dict(out, ok=True, reason='registered')

    def _apart(self, Ra, ta, Rb, tb):
        """Distance of two poses: mm at the part front, deg."""
        return float(np.linalg.norm(Ra @ self.front + ta - Rb @ self.front - tb) * 1e3), _angle(Ra, Rb)

    @staticmethod
    def _differs(d):
        """Two poses count as different: d = (mm at the part front, deg, ...)."""
        return d[0] >= SAME_MM or d[1] >= SAME_DEG

    @classmethod
    def _refusals(cls, gate, rivals, residual_mm, through, cover, spread, env, moved):
        """All reasons to refuse the chosen pose; empty = accepted."""
        return [w for w, bad in (
            ('gate: ' + gate['reason'], not gate['ok']),
            ('second pose', any(not x[2] > SECOND for x in rivals)),
            ('residual too large', not residual_mm <= RES_MAX_MM),
            ('camera sees through the part', not through <= THROUGH_MAX),
            ('part covered by something else', not cover[0] <= HIDDEN_MAX),
            ('too little of the part in view', not cover[1] >= HIDDEN_N),
            ('no depth on the part', not cover[2] <= BLIND_MAX),
            ('thirds disagree', cls._differs(spread)),
            ('outside creep envelope', env[0] > ENV_MM or env[1] > ENV_DEG),
            ('moved too far from the start pose', moved[0] >= MOVE_MM or moved[1] >= MOVE_DEG)) if bad]

    def _estimate(self, depth, joints, last):
        P, c = self._cloud(depth, joints, last[:3, 3])
        out = dict(points=len(P))
        if len(P) < ih.GATE['points']:
            return _no('no visible surface', **out)
        Q = P[np.linspace(0, len(P) - 1, min(N_COARSE, len(P))).astype(int)]
        R, t = self._refine(Q, last[:3, :3] @ self.off_R, last[:3, 3] + self.off_t, c, COARSE, coarse=True, prune=(3, 8))
        res, keep = [self._residual_mm(Q, R[i], t[i], c) for i in range(len(R))], []
        for i in np.argsort(res):
            if np.isfinite(res[i]) and all(self._differs(self._apart(R[i], t[i], R[j], t[j])) for j in keep):
                keep.append(i)
            if len(keep) == KEEP:
                break
        if not keep:
            return _no('weak CAD match', **out)
        R, t = self._refine(P, R[keep], t[keep], c, FULL)
        res = [self._residual_mm(P, R[i], t[i], c) for i in range(len(keep))]
        k = int(np.argmin(res))
        Rb, tb = R[k], t[k]
        rivals = [(*self._apart(R[i], t[i], Rb, tb), res[i] / max(res[k], 1e-9)) for i in range(len(keep)) if i != k]
        rivals = [x for x in rivals if self._differs(x)]
        g = self._gate(P, c, Rb, tb)
        through = self._seen_through(depth, Rb, tb)
        cover = self._hidden(depth, joints, Rb, tb)
        parts = [self._refine(P[i::3], Rb[None], tb[None], c, THIRD) for i in range(3)]
        spread = np.max([self._apart(r[0], x[0], Rb, tb) for r, x in parts], axis=0)
        moved = self._apart(Rb, tb, last[:3, :3], last[:3, 3])
        env = float(np.linalg.norm(tb - self.prior[:3, 3]) * 1e3), _angle(self.prior[:3, :3], Rb)
        why = self._refusals(g, rivals, res[k], through, cover, spread, env, moved)
        out.update({x: g.get(x) for x in ('inliers', 'inlier_fraction', 'residual_mm', 'sigma_t_mm', 'sigma_r_deg', 'covariance')})
        out.update(candidate=ih._pose(Rb, tb).tolist(), dense_residual_mm=round(res[k], 4), seen_through=round(through, 4),
                   hidden=round(cover[0], 4), hidden_n=cover[1], blind=round(cover[2], 4),
                   second=[[round(float(y), 3) for y in x] for x in rivals], spread_mm=round(float(spread[0]), 3),
                   spread_deg=round(float(spread[1]), 3), moved_mm=round(moved[0], 2), moved_deg=round(moved[1], 2),
                   envelope_off_mm=round(env[0], 2), envelope_rot_deg=round(env[1], 2))
        if why:
            return _no('; '.join(why), **out)
        return dict(out, ok=True, reason='accepted', T_wrist_part=out['candidate'])
