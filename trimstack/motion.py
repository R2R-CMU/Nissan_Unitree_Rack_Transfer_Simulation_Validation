"""Stationary right-hand manipulation in simulation, driven by encoder and IMU feedback.

The policy has a separate empty-cell kinematics model. It cannot read contact
arrays or object poses from the simulation. A pull ends in a hold for independent
visual verification. An obstruction or opposed finger effort alone is never
a successful pickup. The entire base pose at docking is a navigation estimate.
"""
import json
import os
from functools import lru_cache
from time import perf_counter
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial import cKDTree


# DEVELOPMENT, diagnostic only (TRIM_CONTACT_DEPTH=1, default off): the rack or self collision message also lists every
# contact found at the pose with its signed distance (m; negative = penetration). The first contact's names and the
# exception type are the same with the flag off, so no decision changes.
CONTACT_DEPTH = os.environ.get('TRIM_CONTACT_DEPTH', '0') == '1'


def collision_message(hits, depth=None):
    """Text of the Unreachable raised by _Arm.ff (hits must be non-empty). hits: [(geom or body names of the contact, signed dist m), ...] in
    contact order. The leading text is the first contact's names (unchanged); depth=True appends all contacts' distances."""
    if not hits:
        raise ValueError('collision_message needs at least one contact')
    depth = CONTACT_DEPTH if depth is None else depth
    text = 'rack or self collision: ' + ', '.join(hits[0][0])
    if depth:
        text += ' | contacts: ' + '; '.join('%s dist %.4f m' % (' <-> '.join(names), dist) for names, dist in hits)
    return text


@lru_cache(maxsize=3)
def _layout(root):
    reach = json.loads((root / 'reach.json').read_text())
    scene = json.loads((root / 'scene.json').read_text())
    return ({s['id']: s for s in reach['slots']},
            {s['id']: s for r in scene['racks'] for s in r['slots']},
            {s['id']: s for s in scene['parts']})


@lru_cache(maxsize=3)
def _model(root):
    return mj.MjModel.from_xml_path(str(root / 'approach.xml'))


def dock_qpos(root, slot):
    """Nominal commanded stance for an already docked robot, before observation."""
    rec = _layout(Path(root))[0][slot]
    pose = np.array(rec['qpos_at_target'], float)
    pose[36:43] = rec['arm_rad'][0]
    return pose


def observe_qpos(root, slot):
    """Initial dock with the torso looking toward the upper rows where required."""
    q = dock_qpos(root, slot)
    design = _layout(Path(root))[1][slot]
    z = design['pos'][2]
    if design['mode'] == 'hang':
        # Stand back so the wrist can clear both slings during the torso sweep.
        crouched = q[21] > .04
        q[:2] = np.asarray(design['pos'][:2]) + [-.47 if crouched else -.51,.32]
        q[21], q[23] = (-.08 if crouched else -.20), .38
    if z > 1.1:
        q[21] = -.50 if z > 1.2 else -.46
        q[23] = .38  # leave room for the unloaded left hand
        if z > 1.2:
            # Tilt the head line of sight upward without tilting the planted feet.
            m = _model(Path(root))
            d = mj.MjData(m)
            d.qpos[:] = q
            mj.mj_kinematics(m,d)
            foot = d.body('left_ankle_roll_link').xpos.copy()
            pitch = np.deg2rad(-9.)
            q[3:7] = [np.cos(pitch/2), 0., np.sin(pitch/2), 0.]
            q[[7,13]] -= pitch
            d.qpos[:] = q
            mj.mj_kinematics(m,d)
            q[:3] += foot - d.body('left_ankle_roll_link').xpos
    return q


# Wrist-IK restarts (DEVELOPMENT, default off) are per arm instance (_Arm.ik_restart), set by the placement planner only.
# No environment read here: carry and pick arms never restart.
IK_RESTARTS, IK_RESTART_SIGMA, IK_RESTART_SEED = 20, 0.3, 20261221
IK_LOG = os.environ.get('TRIM_PLACE_IK_LOG', '0') == '1'   # DEVELOPMENT (default off): wrist IK residual in the failure message


def _rvec(R):
    quat = np.empty(4)
    mj.mju_mat2Quat(quat, np.ascontiguousarray(R).reshape(9))
    omega = np.empty(3)
    mj.mju_quat2Vel(omega, quat, 1.)
    return omega


def _matrix(q):
    buf = np.empty(9)
    mj.mju_quat2Mat(buf, np.ascontiguousarray(q))
    return buf.reshape(3, 3)


# Dev-only: fraction of the open-to-closed travel to pre-flex the index. Must stay below 1 so the
# pre-flex never passes the closed target. Zero (default) leaves the controller unchanged.
PRESHAPE_INDEX_FRAC = float(os.environ.get('TRIM_PRESHAPE_DEV', '0') or 0)
# Dev-only tactile stop threshold (N) on the index pad. 0 disables it. Amendment value is set before evaluation.
PAD_STOP_N = float(os.environ.get('TRIM_PAD_STOP_DEV', '0') or 0)
# 'retry': stop, request a new head image, re-plan once. 'reanchor': tested negative (unreachable at 36 mm).
PAD_STOP_MODE = os.environ.get('TRIM_PAD_MODE', 'retry')

PINCH_GEOMS = ('pad_thumb', 'pad_index', 'pad_middle')
# Turn profiles are fixed per run and recorded in config.json. They are never grasp- or part-selected.
# Experiment (default off): before the fixed 1.30 rad fallback, try intermediate pitches below the profile pitch.
TURN_LADDER_ON = os.environ.get('TRIM_TURN_LADDER', '0') == '1'
TURN_LADDER_PITCHES = (1.40, 1.35)

TURN_PROFILES = {
    'baseline': dict(name='baseline', pitch=1.45, seconds=1.65),
    'pitch175': dict(name='pitch175', pitch=1.75, seconds=1.65),
    'com': dict(name='com', solve=True, seconds=1.65),
    'com_fast': dict(name='com_fast', solve=True, seconds=1.0),
    'baseline_fast': dict(name='baseline_fast', pitch=1.45, seconds=1.0),
}


def _rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.,0,0],[0,c,-s],[0,s,c]])


def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c,0,s],[0,1.,0],[-s,0,c]])


class Unreachable(ValueError):
    """No collision-checked path at the selected dock."""


# Planning-side index clearance (dev knob, off by default; amendment value is set before evaluation).
# With m > 0 the guarded approach must keep every index surface point at least m metres from the CAD
# surface placed at the ESTIMATED part pose. Otherwise the hand is offset in the plane normal to the
# approach by the smallest grid shift that achieves it and keeps thumb and middle closure distances.
INDEX_CLEAR_M = float(os.environ.get('TRIM_INDEX_CLEAR_DEV', '0') or 0)
CLEAR_MIN_STEP_M = .0005
CLEAR_RADIUS_M = .008
CLEAR_PRUNE_M = .02
CLEAR_MAX_EVALS = 24  # reach evaluations per planner instance (bounds the policy tick time)
CLEAR_WALL_S = 20.  # cumulative clearance wall time per planner instance (guards the 70 s sensor reply)
CLEAR_TAPER_WAYPOINTS = 3  # the offset tapers to zero over the last 3 of 16 approach waypoints
CLEAR_OTHER_TOL_M = .001
OTHER_SAMPLES = 400  # per palm/thumb/middle mesh: enough for a 1 mm no-new-contact guard, 4x cheaper
INDEX_BODIES = ('right_hand_index_0_link', 'right_hand_index_1_link')
OTHER_BODIES = ('right_hand_palm_link', 'right_hand_thumb_0_link', 'right_hand_thumb_1_link',
                'right_hand_thumb_2_link', 'right_hand_middle_0_link', 'right_hand_middle_1_link')


def _sample_surface(V, F, n, seed):
    """Area-weighted uniform points on a triangle mesh, in the mesh frame."""
    tri = V[F]
    area = .5*np.linalg.norm(np.cross(tri[:,1]-tri[:,0], tri[:,2]-tri[:,0]), axis=1)
    rng = np.random.default_rng(seed)
    k = rng.choice(len(F), n, p=area/area.sum())
    return np.einsum('nij,ni->nj', tri[k], rng.dirichlet([1., 1., 1.], n))


def _sample_box(half, n, seed):
    rng = np.random.default_rng(seed)
    face = rng.integers(0, 6, n)
    u = rng.uniform(-1., 1., (n, 3))*half
    u[np.arange(n), face % 3] = np.where(face < 3, 1., -1.)*half[face % 3]
    return u


def _sample_sphere(r, n):
    i = np.arange(n)+.5
    phi = np.arccos(1-2*i/n)
    theta = np.pi*(1+5**.5)*i
    return r*np.c_[np.cos(theta)*np.sin(phi), np.sin(theta)*np.sin(phi), np.cos(phi)]


class PartNear:
    """Signed surface distance to the CAD at an estimated pose. Negative means inside the part.

    The sign comes from the outward normal of the nearest surface sample (the STL winding is outward:
    positive signed volume, and the file normals agree with it). Query points farther than CLEAR_PRUNE_M
    outside the part box are skipped and reported as +inf, which is safe for thresholds of a few mm."""
    def __init__(self, V_world, N_world):
        self.data = V_world
        self.normals = N_world
        self.tree = cKDTree(V_world)
        self.lo = V_world.min(0) - CLEAR_PRUNE_M
        self.hi = V_world.max(0) + CLEAR_PRUNE_M

    def query(self, pts):
        keep = np.all((pts >= self.lo) & (pts <= self.hi), axis=1)
        dist = np.full(len(pts), np.inf)
        idx = np.zeros(len(pts), dtype=int)
        if keep.any():
            d, i = self.tree.query(pts[keep])
            side = np.einsum('ij,ij->i', pts[keep]-self.data[i], self.normals[i])
            dist[keep] = np.where(side < 0., -d, d)
            idx[keep] = i
        return dist, idx


def part_tree(T_world_part, visual_path):
    """Surface samples of the CAD at an estimated pose. Uses the same CAD sampler as the estimator."""
    from .vision import _cad
    V, N, _ = _cad(str(visual_path))
    T = np.asarray(T_world_part, float)
    return PartNear(V @ T[:3,:3].T + T[:3,3], N @ T[:3,:3].T)


class _Arm:
    def __init__(self, root, index_clear=None):
        self.root = Path(root)
        # Planning-side index clearance (metres). Explicit per trial; the env default is for dev scripts only.
        self.index_clear = INDEX_CLEAR_M if index_clear is None else float(index_clear)
        self.last_clearance = None
        self.ik_restart = False   # DEVELOPMENT: perturbed restarts on wrist IK failure; set per instance by plan_insert only
        self.last_residual = None  # logging only: last failed wrist solve's residual (pos_mm, rot_deg)
        self.deadline = None      # perf_counter() time after which no further IK restart starts (set by the staged search)
        self.clear_evals = 0
        self.clear_wall = 0.
        self.m = m = _model(root)
        self.d = mj.MjData(m)
        self.stance = None
        self.turn = None  # set by Pick; _tail -> turn_trim reads it (None = baseline turn)
        self.strict_turn = False
        self.turn_record = None
        self.turn_realized = {}
        self.hand = m.body('right_wrist_yaw_link').id
        self.fingers = [m.joint(i).name for i in range(m.njnt - 7, m.njnt)]
        self.feet = [m.body(k+'_ankle_roll_link').id for k in ('left', 'right')]
        self.floor = m.geom('floor').id
        self.pelvis = m.body('pelvis').id
        self.ranges = m.jnt_range[30:37].T
        self.J = np.empty((6, m.nv))
        self.motor = m.actuator_trnid[:, 0]
        self.order = m.jnt_qposadr[self.motor]-7
        self.limit = m.jnt_actfrcrange[self.motor, 1].copy()
        self.kp = np.zeros(43)
        self.kd = np.zeros(43)
        self.ctx = None
        for i, j in enumerate(self.motor):
            name = m.joint(j).name
            if '_hand_' in name:
                kp, kd = 10., .12
            elif '_wrist_' in name:
                kp, kd = 120., 2.5
            elif 'shoulder' in name or 'elbow' in name:
                kp, kd = 255., 9.
            elif 'ankle' in name:
                kp, kd = 650., 23.
            elif 'waist' in name:
                kp, kd = 600., 25.
            else:
                kp, kd = 800., 27.
            self.kp[i], self.kd[i] = kp, kd

    def fingers_q(self, spec):
        q = np.array([spec[n] for n in self.fingers])
        if (not np.isfinite(q).all() or np.any(q < self.m.jnt_range[-7:, 0] - 1e-5)
                or np.any(q > self.m.jnt_range[-7:, 1] + 1e-5)):
            raise Unreachable('finger limit')
        return q

    def finger_points(self, bodies):
        """Surface samples of the named finger links, in each geom's local frame. Cached per body set."""
        cache = self.__dict__.setdefault('_pts', {})
        if bodies not in cache:
            m, out = self.m, []
            for g in range(m.ngeom):
                if m.body(m.geom_bodyid[g]).name not in bodies:
                    continue
                kind = m.geom_type[g]
                if kind == 7:
                    mid = m.geom_dataid[g]
                    va, vn, fa, fn = m.mesh_vertadr[mid], m.mesh_vertnum[mid], m.mesh_faceadr[mid], m.mesh_facenum[mid]
                    local = _sample_surface(m.mesh_vert[va:va+vn].astype(float), m.mesh_face[fa:fa+fn],
                                            OTHER_SAMPLES if bodies == OTHER_BODIES else 1500, g)
                elif kind == 6:
                    local = _sample_box(m.geom_size[g].astype(float), 1500, g)
                elif kind == 2:
                    local = _sample_sphere(float(m.geom_size[g][0]), 400)
                else:
                    raise ValueError('unexpected finger geometry type %d' % kind)
                out.append((g, local))
            cache[bodies] = out
        return cache[bodies]

    def finger_world(self, q, bodies):
        self.d.qpos[:] = q
        mj.mj_kinematics(self.m, self.d)
        return np.vstack([self.d.geom_xpos[g] + local @ self.d.geom_xmat[g].reshape(3, 3).T
                          for g, local in self.finger_points(bodies)])

    def _tree(self, estimate, visual):
        """Estimated-pose part tree, built once per estimate (plan() runs once per posture attempt)."""
        key = (np.asarray(estimate, float).tobytes(), str(visual))
        if self.__dict__.get('_tree_key') != key:
            self._tree_key, self._tree_val = key, part_tree(estimate, visual)
        return self._tree_val

    def _reach(self, q, p, R, approach, offsets=None):
        """Joint configurations along the straight approach, with fingers already set open in q.
        offsets, when given, is a lateral (y, z) shift per waypoint; None keeps the nominal path."""
        reach = []
        for i, dx in enumerate(np.linspace(-approach, 0, 16)):
            target = p+[dx,0,0] if offsets is None else p+[dx,0,0]+offsets[i]
            q = self.solve(q, target, R)
            reach.append(q)
        if np.max(np.abs(np.diff(reach, axis=0))) > .28:
            raise Unreachable('discontinuous approach')
        return reach

    def _clear_index(self, init, open_q, p, R, approach, tree, reach):
        """Lateral offset of the approach that keeps every index surface point m from the estimated part.

        The offset is zero at the grasp pose and tapers over the last waypoints, so the grasp and the
        tail keep the library transform exactly. Directions are tried in a fixed order: the index-to-part
        normal, then hand +y, -y, +z, -z (projected into the plane normal to the approach). The first
        direction whose secant search reaches m is used. Thumb, middle and palm may not come closer than
        the nominal approach does (within CLEAR_OTHER_TOL_M). If nothing reaches m within the planning
        bound, the best trial is used when it improves on the nominal clearance, otherwise the nominal
        path. Every outcome is logged in last_clearance['mode'].
        """
        self._call_started = perf_counter()
        try:
            return self._clear_search(init, open_q, p, R, approach, tree, reach)
        finally:
            self.clear_wall += perf_counter() - self._call_started

    def _over_budget(self):
        """Evaluation budget, or cumulative wall time including the call in progress."""
        return (self.clear_evals >= CLEAR_MAX_EVALS or
                self.clear_wall + (perf_counter() - self._call_started) > CLEAR_WALL_S)

    def _clear_directions(self, near_index, near_part, R, raw):
        """Fixed order: contact normal, hand +y, hand -y, hand +z, hand -z (projected to the plane normal to the approach).
        The contact normal is flipped when the index is already inside the part, so it always points out."""
        dirs = []
        normal = (near_index - near_part) * (-1. if raw < 0 else 1.)
        for c in (normal, R[:,1], -R[:,1], R[:,2], -R[:,2]):
            v = np.r_[0., c[1], c[2]]
            if np.linalg.norm(v) > 1e-9:
                dirs.append(v/np.linalg.norm(v))
        return dirs

    def _clear_search(self, init, open_q, p, R, approach, tree, reach):
        m = self.index_clear
        def scan(rs):
            near = (np.inf, None, None)
            for r in rs:
                pts = self.finger_world(r, INDEX_BODIES)
                dd, idx = tree.query(pts)
                j = int(np.argmin(dd))
                if dd[j] < near[0]:
                    near = (float(dd[j]), pts[j], tree.data[idx[j]])
            return near
        def others_min(rs):
            return min(float(tree.query(self.finger_world(r, OTHER_BODIES))[0].min()) for r in rs)
        raw, near_index, near_part = scan(reach)
        base = dict(raw_mm=round(1000*raw, 2), evals=self.clear_evals)
        self.last_clearance = dict(base, mode='clear', shift_mm=0.)
        if raw >= m:
            return reach
        dirs = self._clear_directions(near_index, near_part, R, raw)
        if self._over_budget() or not dirs:
            self.last_clearance = dict(base, mode='bound_nominal', shift_mm=0.)
            return reach
        taper = np.clip((15-np.arange(16))/float(CLEAR_TAPER_WAYPOINTS), 0., 1.)
        base_other = others_min(reach)
        seed = init.copy()
        seed[-7:] = open_q
        best = None  # (clearance, trial, step, direction index)
        for k, direction in enumerate(dirs):
            step = max(CLEAR_MIN_STEP_M, m - raw)
            while step <= CLEAR_RADIUS_M + 1e-9:
                if self._over_budget():
                    break
                self.clear_evals += 1
                offsets = [direction*step*w for w in taper]
                try:
                    trial = self._reach(seed, p, R, approach, offsets)
                except Unreachable:
                    break
                clr = scan(trial)[0]
                if others_min(trial) < base_other - CLEAR_OTHER_TOL_M:
                    break
                if best is None or clr > best[0]:
                    best = (clr, trial, step, k)
                if clr >= m:
                    self.last_clearance = dict(base, mode='direct', direction=k, shift_mm=round(1000*float(step), 2),
                                               dir_y=round(float(direction[1]), 3), dir_z=round(float(direction[2]), 3),
                                               final_mm=round(1000*clr, 2), other_base_mm=round(1000*base_other, 2),
                                               other_shift_mm=round(1000*others_min(trial), 2), evals=self.clear_evals)
                    return trial
                step += max(CLEAR_MIN_STEP_M, 1.2*(m - clr))
            if self._over_budget():
                break
        if best is not None and best[0] > raw:
            self.last_clearance = dict(base, mode='fallback_best', direction=best[3], shift_mm=round(1000*float(best[2]), 2),
                                       final_mm=round(1000*best[0], 2), evals=self.clear_evals)
            return best[1]
        self.last_clearance = dict(base, mode='fallback_nominal', shift_mm=0., evals=self.clear_evals)
        return reach

    def solve(self, seed, xyz, R):
        """Constrained damped least squares on the nominal robot and hand model.
        DEVELOPMENT (ik_restart=True, placement planner only, default off): when the solve from seed fails, retry from fixed, deterministic
        perturbations of the seed's arm posture (IK_RESTARTS of them, sigma IK_RESTART_SIGMA rad). Successful solves are
        unchanged, so the flag can only turn failures into solutions."""
        self.last_residual = None      # logging only: a restart that succeeds must not leave a stale failure residual
        q = self._solve_once(seed, xyz, R, raise_on_fail=not self.ik_restart)
        if q is not None or not self.ik_restart:
            return q
        rng = np.random.default_rng(IK_RESTART_SEED)
        lo, hi = self.ranges
        for _ in range(IK_RESTARTS):
            if self.deadline is not None and perf_counter() > self.deadline:
                raise Unreachable('wrist IK restart budget spent')
            s = np.array(seed, float)
            s[36:43] = np.clip(s[36:43] + rng.normal(0., IK_RESTART_SIGMA, 7), lo + .012, hi - .012)
            q = self._solve_once(s, xyz, R, raise_on_fail=False)
            if q is not None:
                return q
        raise Unreachable('wrist IK')

    def _solve_once(self, seed, xyz, R, raise_on_fail=True):
        """One damped least-squares solve; returns the converged qpos, or raises (raise_on_fail) / returns None."""
        d, m = self.d, self.m
        d.qpos[:] = seed
        low, high = self.ranges[0] + .012, self.ranges[1] - .012
        q = d.qpos[36:43]
        for k in range(55):
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            err = xyz - d.xpos[self.hand]
            omega = _rvec(R @ d.xmat[self.hand].reshape(3, 3).T)
            if np.linalg.norm(err) < .00018 and np.linalg.norm(omega) < .002:
                return d.qpos.copy()
            mj.mj_jacBody(m, d, self.J[:3], self.J[3:], self.hand)
            A = self.J[:, 35:42].copy()
            A[3:] *= .14
            e = np.r_[err, .14 * omega]
            for _ in range(7):
                dq = A.T @ np.linalg.solve(A @ A.T + .00018 * np.eye(6), e)
                stuck = ((q < low+1e-6) & (dq < 0)) | ((q > high-1e-6) & (dq > 0))
                if not np.any(stuck):
                    break
                A[:, stuck] = 0
            if np.linalg.norm(dq) < 1e-6:
                break
            q[:] = np.clip(q + dq * (.18 / max(.18, np.max(abs(dq)))), low, high)
        # Logging only: residual of the last iterate, computed on a scratch MjData so d (and every later solve) is untouched.
        if getattr(self, '_res_d', None) is None:
            self._res_d = mj.MjData(m)
        self._res_d.qpos[:] = d.qpos
        mj.mj_kinematics(m, self._res_d)
        self.last_residual = dict(pos_mm=round(1e3 * float(np.linalg.norm(xyz - self._res_d.xpos[self.hand])), 2),
                                  rot_deg=round(float(np.degrees(np.linalg.norm(
                                      _rvec(R @ self._res_d.xmat[self.hand].reshape(3, 3).T)))), 2))
        if IK_LOG and raise_on_fail:
            # DEVELOPMENT, logging only (TRIM_PLACE_IK_LOG=1, default off): residual of the last iterate, in the message
            raise Unreachable('wrist IK (last iterate residual %s)' % self.last_residual)
        if raise_on_fail:
            raise Unreachable('wrist IK')
        return None

    def ff(self, pose, weight=0., point=None):
        """Motor torque for a stationary pose with a planned load at its nominal COM."""
        d, m = self.d, self.m
        d.qpos[:] = pose
        mj.mj_forward(m, d)
        hits = [([m.geom(g).name or m.body(m.geom_bodyid[g]).name for g in c.geom], float(c.dist))
                for c in d.contact if self.floor not in c.geom and c.dist <= 0]
        if hits:
            raise Unreachable(collision_message(hits))
        f = d.qfrc_bias.copy()
        mass = m.body_subtreemass[self.pelvis]
        com = d.subtree_com[self.pelvis].copy()
        if weight:
            mj.mj_jac(m, d, self.J[:3], None, point, self.hand)
            f += self.J[2] * weight * 9.81
            com = (mass*com + weight*point) / (mass+weight)
        for i, foot in enumerate(self.feet):
            y = d.xpos[foot, 1]
            y_other = d.xpos[self.feet[1-i], 1]
            normal = 9.81*(mass+weight)*(com[1] - y_other)/(y-y_other)
            if normal < 0:
                raise Unreachable('support limit')
            mj.mj_jac(m, d, self.J[:3], None, np.array([com[0], y, 0.]), foot)
            f -= self.J[2] * normal
        torque = f[self.m.jnt_dofadr[self.motor]]
        if np.any(np.abs(torque) > self.limit):
            raise Unreachable('static torque limit')
        return torque

    def bank(self, poses, masses=None, points=None):
        if masses is None:
            masses = [0.] * len(poses)
            points = [None] * len(poses)
        ff = np.array([self.ff(q, w, p) for q, w, p in zip(poses, masses, points)])
        return np.asarray(poses)[:, 7:][:, self.order], ff

    def plan(self, start, rec, part, estimate, candidate, lift_m, pull_m):
        h = estimate @ np.asarray(candidate['T_part_hand'])
        if h.shape != (4,4) or not np.isfinite(h).all() or abs(np.linalg.det(h[:3,:3])-1)>.001:
            raise Unreachable('invalid hand transform')
        open_q = self.fingers_q(candidate['open'])
        shut_q = self.fingers_q(candidate['close'])
        # Index pre-flex during the approach so the index trails the thumb (amendment pending).
        # Zero by default. Dev feasibility only reads TRIM_PRESHAPE_DEV.
        if PRESHAPE_INDEX_FRAC:
            if not 0 < PRESHAPE_INDEX_FRAC < 1:
                raise ValueError('pre-shape fraction must be in (0, 1)')
            for name in ('right_hand_index_0_joint', 'right_hand_index_1_joint'):
                j = self.fingers.index(name)
                step = np.sign(shut_q[j]-open_q[j])
                open_q[j] = open_q[j] + step*PRESHAPE_INDEX_FRAC*abs(shut_q[j]-open_q[j])
        approach = max(.110 if self.sling else .085, float(candidate.get('approach_m', .09)))
        if approach > .22:
            raise Unreachable('approach too long at this dock')
        point = (estimate @ np.r_[part['com_m'],1])[:3]
        p, R = h[:3,3], h[:3,:3]
        # Solve from the nominal approach first, retry from the interior IK seed.
        path = None
        other = start.copy()
        other[36:43] = rec["qpos_at_target"][36:43]
        self.last_clearance = None
        tree = self._tree(estimate, Path(self.root)/part['visual']) if self.index_clear > 0 else None
        for init in [start, other]:
            try:
                q = init.copy()
                q[-7:] = open_q
                reach = self._reach(q, p, R, approach)
                if tree is not None:
                    reach = self._clear_index(init, open_q, p, R, approach, tree, reach)
                pre = np.linspace(start, reach[0], 35)
                duration = max(.78, .95 * np.max(np.abs(pre[-1]-pre[0])))
                closure = np.linspace(reach[-1], np.r_[reach[-1][:-7], shut_q], 18)
                path = [('align',duration,*self.bank(pre)), ('guarded approach',1.15,*self.bank(reach)),
                        ('close',.52,*self.bank(closure)),('check grip',.22,*self.bank(closure[-1:]))]
                break
            except Unreachable as e:
                why = str(e)
                path = None
        if path is None:
            raise Unreachable(why)
        self.ctx = dict(start=start.copy(), p=p.copy(), R=R.copy(), point=point.copy(), part=part,
                        candidate=candidate, lift_m=lift_m, pull_m=pull_m, shut_q=shut_q.copy())
        path.extend(self._tail(closure[-1], start, p, R, point, part, candidate, lift_m, pull_m))
        return path

    def reanchor(self, sensed, ctx, bank_index):
        """Early tactile stop. Re-anchor the rest of the plan to the measured wrist pose.

        Closure runs from the current arm pose to the library's closed fingers. Lift, withdraw
        and hold are rebuilt as the same relative offsets from the measured wrist, with the
        planned orientation. An unreachable or colliding tail raises Unreachable (grasp aborted).
        """
        q_joint = np.empty(43)
        q_joint[self.order] = sensed
        q = np.r_[ctx['start'][:7], q_joint]
        self.d.qpos[:50] = q[:50]
        mj.mj_kinematics(self.m, self.d)
        p_meas = self.d.xpos[self.hand].copy()
        closed = q.copy()
        closed[-7:] = ctx['shut_q']
        closure = np.linspace(q, closed, 18)
        shift = p_meas - ctx['p']
        try:
            tail = self._tail(closed.copy(), ctx['start'], p_meas, ctx['R'], ctx['point'] + shift,
                              ctx['part'], ctx['candidate'], ctx['lift_m'], ctx['pull_m'])
        except Unreachable as exc:
            raise Unreachable('%s (wrist shift %.1f mm)' % (exc, 1000*np.linalg.norm(shift)))
        return ([('close', .52, *self.bank(closure)), ('check grip', .22, *self.bank(closure[-1:]))] + tail,
                float(np.linalg.norm(shift)))

    def _tail(self, q, start, p, R, point, part, candidate, lift_m, pull_m):
        """Lift, withdraw, optional hang and hold from arm configuration q and hand pose (p, R).
        Re-anchor uses the same code with the measured wrist pose after an early tactile stop."""
        path = []
        long_pull = pull_m > .30
        duration = 2.70 if long_pull else .95
        span = np.linspace(0.,1.,75 if long_pull else 12)
        delta = [[-pull_m*u, self.dy*min(1.,u*(4. if long_pull else 1.)), lift_m] for u in span]
        for name, seconds, relative in [
                ('lift', .6, [[0.,0.,dz] for dz in np.linspace(0.,lift_m,9 if long_pull else 8)]),
                ('withdraw', duration, delta)]:
            track = []
            for ri, dp in enumerate(relative):
                u = ri/(len(relative)-1)
                if long_pull and name == 'withdraw':
                    # Sweep the shoulders back without moving the planted feet.
                    q[19:22] = start[19:22]*(1.-u) + u*self.exit_torso
                pitch = self.pitch*(u if name == 'lift' else 1.)
                c, s = np.cos(pitch), np.sin(pitch)
                q = self.solve(q, p+dp, np.array([[c,0,s],[0,1.,0],[-s,0,c]])@R)
                track.append(q.copy())
            if np.max(np.abs(np.diff(track,axis=0))) > .28:
                raise Unreachable('discontinuous ' + name)
            # The object can still rest on the shelf. Only partly compensate its weight.
            mass = .45 * part['mass_kg']
            masses = np.linspace(0, mass, len(track)) if name=='lift' else np.full(len(track), mass)
            path.append((name,seconds,*self.bank(track,masses,point+np.asarray(relative))))
        if long_pull:
            path.append(self.turn_trim(q, part, candidate))
        path.append(('hold for visual check',7. if long_pull else .42,path[-1][2][-1:],path[-1][3][-1:]))
        return path

    def turn_trim(self, q, part, candidate):
        """Select the turn for this profile. On failure, fall back to the fixed 1.30 rad turn.

        The realized target, posture and fallback are recorded for every attempt.
        """
        profile = self.turn or TURN_PROFILES['baseline']
        posture = self.stance
        ladder = None
        try:
            if profile.get('solve'):
                segment = self.hang(q, part, candidate, seconds=profile['seconds'], solve=True)
            else:
                segment = self.hang(q, part, candidate, pitch=profile['pitch'], seconds=profile['seconds'])
            fallback = False
        except Unreachable as exc:
            if self.strict_turn:
                raise
            reason = str(exc)
            segment = None
            if TURN_LADDER_ON and not profile.get('solve'):
                for pitch_try in TURN_LADDER_PITCHES:
                    if pitch_try >= profile['pitch']:
                        continue
                    try:
                        segment = self.hang(q, part, candidate, pitch=pitch_try, seconds=profile['seconds'])
                    except Unreachable:
                        continue
                    ladder = pitch_try
                    break
            if segment is None:
                segment = self.hang(q, part, candidate, pitch=1.30)
                fallback = True
            else:
                fallback = False
        self.turn_record = dict(profile=profile['name'], fallback=fallback, posture=posture,
                                **({'fallback_reason': reason} if fallback else {}),
                                **({'ladder_pitch': ladder} if (not fallback and ladder is not None) else {}),
                                **self.turn_realized)
        return segment

    def _pinch_hand(self, q, candidate):
        """Pinch centroid in the wrist frame: finger pad geoms at the closed grasp posture."""
        d, m = self.d, self.m
        saved = d.qpos.copy()
        try:
            d.qpos[:] = q
            for name, value in zip(self.fingers, self.fingers_q(candidate['close'])):
                d.qpos[m.joint(name).qposadr[0]] = value
            mj.mj_kinematics(m, d)
            R = d.xmat[self.hand].reshape(3,3)
            origin = d.xpos[self.hand]
            tips = [d.geom_xpos[m.geom(g).id] for g in PINCH_GEOMS]
        finally:
            d.qpos[:] = saved
            mj.mj_kinematics(m, d)
        return np.mean([R.T@(x - origin) for x in tips], axis=0)

    def hang(self, q, part, candidate, pitch=1.45, seconds=1.65, solve=False):
        """Reduce the gravity moment after full withdrawal. Feet remain planted.

        With solve=True the target is the (pitch, roll) that puts the part centre of
        mass closest to directly below the pinch. Candidates are tried in order of
        residual offset and the first kinematically feasible turn is used. The
        target uses the planned grasp, CAD mass centre and kinematic finger posture
        only. Each turn checks the complete part box against both rack fronts. This
        is a predicted clearance, not proof of retention.
        """
        self.ff(q)
        hand = self.d.xpos[self.hand].copy()
        R = self.d.xmat[self.hand].reshape(3,3).copy()
        H = np.linalg.inv(np.asarray(candidate['T_part_hand']))
        com = np.asarray(part['com_m'])
        com_hand = H[:3,:3]@com + H[:3,3]
        pinch = self._pinch_hand(q, candidate)
        lever = com_hand - pinch
        if solve:
            ranked = []
            for p_try in np.linspace(.9, 2.3, 141):
                for r_try in np.linspace(-.6, .6, 49):
                    world = _rot_x(r_try)@_rot_y(p_try)@R@lever
                    ranked.append((float(np.linalg.norm(world[:2])), abs(r_try), p_try, r_try, float(world[2])))
            # COM must lie below the pinch (lever z < 0 in the world frame). Cap the attempts.
            ranked = sorted(x for x in ranked if x[4] < 0.)[:1200]
            if not ranked:
                raise Unreachable('no COM-under-pinch turn in range')
            last = None
            for k, (_, _, pitch_try, roll_try, _) in enumerate(ranked):
                try:
                    segment = self._turn(q, part, H, com, hand, R, lever, pitch_try, roll_try, seconds)
                except Unreachable as exc:
                    last = exc
                    continue
                self.turn_realized.update(ideal_pitch=round(float(ranked[0][2]),4), ideal_roll=round(float(ranked[0][3]),4),
                                          ideal_offset_mm=round(1000*float(ranked[0][0]),2), attempts=k+1)
                return segment
            raise last
        return self._turn(q, part, H, com, hand, R, lever, pitch, 0., seconds)

    def _turn(self, q, part, H, com, hand, R, lever, pitch, roll, seconds):
        steps = 32 if pitch <= 1.45 else int(np.ceil(32*pitch/1.45))
        half = .5*np.asarray(part['size_m'])
        poses, centers = [], []
        for u in np.linspace(0.,1.,steps):
            r = _rot_y(pitch*u)@R
            if roll:
                r = _rot_x(roll*u)@r
            x = hand + u*np.array([.05,-.04,0.])
            Q = r@H[:3,:3]
            p = x + r@H[:3,3]
            extent = np.abs(Q)@half
            if p[0]+extent[0] > -.015 or p[2]-extent[2] < .08:
                raise Unreachable('insufficient predicted clearance for turning trim')
            q = self.solve(q,x,r)
            poses.append(q.copy())
            centers.append(p + Q@com)
        if np.max(np.abs(np.diff(poses,axis=0))) > .23:
            raise Unreachable('discontinuous wrist turn')
        self.turn_realized = dict(pitch=round(float(pitch),4), roll=round(float(roll),4),
                                  seconds=seconds,
                                  end_offset_mm=round(1000*float(np.linalg.norm((r@lever)[:2])),2))
        weight = part['mass_kg']*np.linspace(.45,1.,len(poses))
        return ('turn trim downward',seconds,*self.bank(poses,weight,centers))


class Pick:
    """Motor policy for a single observed part. No simulator data handle is accepted."""
    def __init__(self, root, slot, T_world_part, candidates, *, start=None, lift_m=None, pull_m=None, index_clear=None, turn=None,
                 ik_restart=False):
        started = perf_counter()
        root = Path(root)
        self.slot = slot
        recs, slots, parts = _layout(root)
        rec = recs[slot]
        self.arm = arm = _Arm(root, index_clear)
        # DEVELOPMENT (dev flag pick_ik_restart, default off): the same deterministic wrist-IK restarts the insert planner uses.
        arm.ik_restart = bool(ik_restart)
        self.initial_qpos = dock_qpos(root, slot) if start is None else np.asarray(start).copy()
        self.phase = 'settle'
        self.reason = ''
        self.done = False
        self.retry_enabled = True  # the controller clears this after one retry
        self.candidate = None
        self.rejected = []
        self.clearance = None
        self.t = 0.
        self.index = 0
        self.obstruction = 0.
        self.lost = 0.
        self.grip_effort = 0.
        self.path = [('settle',.35,*arm.bank([self.initial_qpos]))]
        slot_info = slots[slot]
        part = parts[slot_info['part']]
        clearance = slot_info['size'][2] - part['size_m'][1 if slot_info['mode']=='hang' else 2]
        # Fixture-level settings for the right hand. Part data never selects a grasp ID.
        # Sling pockets need more lead-in and a small pitch to take the rear off the sling.
        arm.sling = slot_info['mode'] == 'hang'
        if turn and turn not in TURN_PROFILES:
            raise ValueError('Unknown turn profile')
        arm.turn = TURN_PROFILES[turn] if turn else None
        self.turn = None
        arm.pitch = -.05 if arm.sling else 0.
        arm.dy = .006 if arm.sling else 0.
        lift = min(.014 if arm.sling else .004, max(.001,.48*clearance)) if lift_m is None else lift_m
        full = arm.sling and self.initial_qpos[0] < -.42
        crouched = dock_qpos(root,slot)[21] > .04
        arm.exit_torso = np.array([.20,-.25,-.16] if crouched else [-.20,0.,0.])
        if pull_m is None:
            # The aperture must clear the complete trim plus an external margin.
            pull_m = (part['size_m'][0] + .0585 if full else .115) if arm.sling else .085
        if not (.0 < pull_m <= .54 and .0 < lift <= .055):
            raise ValueError('Unreachable pull or lift request')
        if T_world_part is not None:
            T = np.asarray(T_world_part,dtype=float)
            if T.shape != (4,4) or not np.isfinite(T).all():
                raise ValueError('T_world_part must be finite SE(3)')
            profile_nonbase = arm.turn is not None and arm.turn['name'] != 'baseline'
            chosen = chosen_stance = base_segments = base_record = None
            for stage in ((0, 1) if profile_nonbase else (0,)):
                arm.strict_turn = False
                arm.turn = None if stage == 0 else TURN_PROFILES[turn]
                if stage == 1 and chosen is None:
                    break
                if stage == 1:
                    # Re-plan the chosen candidate with the clearance budget it had in stage 0, so the
                    # profile turn does not change the approach through a spent budget.
                    arm.clear_evals, arm.clear_wall = chosen_budget
                for cand in ([chosen] if stage == 1 else candidates):
                    budget = (arm.clear_evals, arm.clear_wall)
                    try:
                        ready = self.initial_qpos.copy()
                        ready[21:24] = dock_qpos(root,slot)[21:24]
                        if full:
                            ready[19:22] = [.85,.25,.46] if crouched else [.85,.30,.40]
                        elif arm.sling and ready[21] > .04:
                            # In a crouch, turn and cant the shoulder for wrist-roll clearance.
                            ready[19:21] = [-.25, -.20]
                        if slot_info['row'] == 1:
                            ready[:19] = dock_qpos(root,slot)[:19]
                        # Nearby torso poses absorb small estimated roll changes without
                        # forcing the wrist beyond its stops. Each attempt must pass the
                        # same joint, collision and loaded equilibrium checks.
                        postures = [ready[19:22].copy()]
                        if full and not crouched:
                            postures += [[.80,.21,.35],[.60,.30,.40],[.85,.25,.46],[.60,0.,.40],[.30,0.,.40],[.75,.12,.46]]
                        if full and crouched:
                            postures += [[.60,0.,.46], [.30,0.,.46], [.75,.12,.46]]
                        if stage == 1:
                            postures = [chosen_stance]
                        for stance in postures:
                            ready[19:22] = stance
                            try:
                                arm.stance = [float(x) for x in stance]
                                segments = arm.plan(ready, rec, part, T, cand, lift, pull_m)
                            except Unreachable as exc:
                                failure = str(exc)
                            else:
                                break
                        else:
                            raise Unreachable(failure)
                        if not np.allclose(ready, self.initial_qpos):
                            orient = np.linspace(self.initial_qpos, ready, 40)
                            # Keep left arm clear of the hip until the torso returns upright.
                            if slot_info['row'] == 1:
                                orient[:,23] = np.interp(np.linspace(0,1,40), [0.,.70,1.],
                                                          [orient[0,23],orient[0,23],ready[23]])
                            orient[:,3:7] /= np.linalg.norm(orient[:,3:7],axis=1,keepdims=True)
                            segments.insert(0, ('orient torso',1.55 if full else 1.4,*arm.bank(orient)))
                    except Unreachable as e:
                        if stage == 0:
                            self.rejected.append({'id':cand.get('id'),'reason':str(e)})
                    else:
                        if stage == 0:
                            chosen, chosen_stance = cand, list(arm.stance)
                            base_segments, base_record = segments, arm.turn_record
                            base_clearance, base_ctx, chosen_budget = arm.last_clearance, arm.ctx, budget
                        else:
                            self.candidate = cand
                            self.clearance = arm.last_clearance
                            self.turn = arm.turn_record
                            self.path.extend(segments)
                        break
                if self.candidate is not None:
                    break
            if chosen is not None and self.candidate is None:
                # The profile turn was infeasible at the baseline posture. Keep the baseline
                # turn and mark the record, so the trial counts as a configuration mismatch.
                self.candidate = chosen
                if profile_nonbase:
                    base_record = dict(base_record, profile=TURN_PROFILES[turn]['name'], fallback=True,
                                       fallback_reason='profile turn infeasible at baseline posture; baseline turn used',
                                       **({'base_fallback_reason': base_record['fallback_reason']} if base_record.get('fallback') else {}))
                self.turn = base_record
                self.clearance = base_clearance
                arm.ctx = base_ctx  # the executed path is the baseline plan (index-pad re-anchor uses it)
                arm.turn = None     # and its baseline turn
                self.path.extend(base_segments)
        self.target, self.ff = self.path[0][2][0], self.path[0][3][0]
        self.hold_reason = ('no feasible grasp at this dock' if T_world_part is not None
                            else 'part pose unavailable') if self.candidate is None else ''
        self.plan_s = perf_counter() - started

    def _finish(self,reason):
        self.phase = 'hold'
        self.done = True
        self.reason = reason

    def step(self, q, qd, imu, dt=.001, tactile=None):
        """Input 43 encoder angles and speeds in joint order, pelvis IMU wxyz. Returns 43 torques."""
        a = self.arm
        sensed = np.asarray(q)[a.order]
        rates = np.asarray(qd)[a.order]
        if not self.done:
            if not np.isfinite(sensed).all() or not np.isfinite(rates).all() or not np.isfinite(imu).all():
                self._finish('invalid sensor data')
                return np.zeros(43)
            if _matrix(np.asarray(imu, dtype=float))[2,2] < .94:
                self._finish('pelvis tilt limit')
            else:
                if (PAD_STOP_N and tactile is not None and self.path[self.index][0] == 'guarded approach'
                        and self.arm.ctx is not None and tactile[0] > PAD_STOP_N):
                    if PAD_STOP_MODE == 'retry':
                        self._finish('index pad contact: retry' if self.retry_enabled else 'grasp aborted: second index contact')
                        return np.zeros(43)
                    try:
                        segments, shift = self.arm.reanchor(sensed, self.arm.ctx, self.index)
                    except Unreachable as exc:
                        self._finish('grasp aborted: ' + str(exc))
                        return np.zeros(43)
                    self.path = self.path[:self.index] + segments
                    self.reanchor_mm = round(1000*shift, 2)
                    self.stop_index = self.index
                name,duration,angles,ff = self.path[self.index]
                self.phase = name
                self.t += dt
                u = min(1., self.t/duration)
                frac = (3.-2.*u)*u*u*(len(angles)-1)
                k = int(frac)
                a2 = min(k+1,len(angles)-1)
                self.target = angles[k] + (frac-k)*(angles[a2]-angles[k])
                self.ff = ff[k] + (frac-k)*(ff[a2]-ff[k])
                err = np.abs(sensed-self.target)
                # Opposing finger effort estimated solely from encoder tracking residual.
                effort = np.minimum(err[-7:] * a.kp[-7:], a.limit[-7:])
                self.grip_effort = float(min(effort[:3].max(),effort[3:].max()))
                if name=='guarded approach':
                    # Forceful early contact or unexpected tracking loss before closure.
                    self.obstruction = self.obstruction+dt if err[-7:].max()>.045 or err[29:36].max()>.09 else 0.
                    if self.obstruction>.040:
                        self._finish('early contact during approach')
                if name in ('lift','withdraw','turn trim downward','hold for visual check'):
                    self.lost = self.lost + dt if self.grip_effort < .045 else 0.
                    if self.lost>.065:
                        self._finish('opposed finger load lost')
                if not self.done and self.t>=duration:
                    if name=='check grip' and self.grip_effort < .06:
                        self._finish('no opposed finger load')
                    else:
                        self.t = 0.
                        self.index += 1
                        if self.index == len(self.path):
                            self._finish(self.hold_reason or 'visual lift confirmation required')
        return np.clip(self.ff + a.kp*(self.target-sensed) - a.kd*rates, -a.limit, a.limit)

