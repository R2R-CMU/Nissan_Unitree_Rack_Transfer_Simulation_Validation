"""Slot insertion planner for the part held in the right hand, robot standing still at the destination rack (stage 2 of run B). DEVELOPMENT.

Pure geometry: no clock in any decision, no environment variable, no file except the robot model that the caller names, no simulator state.
Every measured quantity is an argument; the caller supplies its own estimates (encoders, rest pose of the pelvis, wrist camera).

    geo  = Geometry(model, grasp_links)                                            once; robot model with the nominal racks and the part
    plan = plan_nominal(geo, q_start, posture, pelvis_pos, pelvis_quat, W)         once per stand, before the image
    r1   = correct(plan['path'], base_shift, W_measured, t_image)                  after the image at the waiting point (leg 1, rest, leg 2)
    r2   = correct(plan['path'], base_shift2, W2, t_image2, leg=2, q_now=q_stop)   after the image at the 0.20 m stop (leg 2)
Both calls raise PathRefusal(rule, body_pair, value, limit, row, detail) instead of returning a path that breaks a rule. For leg 2 pass the
NOMINAL path again, never the corrected one: base_shift always counts from the pelvis pose stored in the path that is passed.

  q_start, q_now  8 commanded joint angles at rest, order JOINTS: 7 right arm joints, waist yaw [rad]
  posture         dict joint name -> rad for every other robot hinge joint (geo.posture_joints: legs, left arm, waist roll/pitch, all fingers)
  pelvis_pos/quat pelvis pose in the rack frame [m; w x y z]; rack front plane x = 0, inside x > 0, robot left = +y
  W, W_measured   4x4 part pose in the wrist frame (right_wrist_yaw_link)
  base_shift      dx, dy, dz [m], droll, dpitch, dyaw [rad] of the measured pelvis against the path, see base_shift_of()
  t_image         time stamp of the image [s]; row 0 of the result belongs at t_image + START_S, from the commanded joints at rest

Computing budget: fixed numbers of solver rounds and iterations; planning_ticks is the fixed slot (PLAN_TICKS, CORRECT_TICKS), so the
simulated time does not depend on the speed of the machine. wall_ms is for the log only.

Goal of the part in the slot, one per leg, fixed in the rack frame: level, turned by yaw about world z, part origin at (y, z).
Target line from a part pose (R0, p0) to a goal (R1, y1, z1):
  R(u) = exp(u log(R1 R0')) R0,   p(u, s) = p0 + u (0, y1 - y0, z1 - z0) + (s, 0, 0)
  leg 1: from wrist(q_now) W; u 0 -> 1 while the part front is at x <= -0.010 m, s until the front is at 0.20 m, rest hold_s;
  leg 2: from the pose at the stop; s until the front is at 0.462 m (full depth), u 0 -> 1 in the first half of the time.
"""
import copy
import math
import time

import mujoco
import numpy as np
from scipy.interpolate import CubicSpline, PPoly
from scipy.linalg import solveh_banded
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation as Rot

ARM = ('right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
       'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint')
WAIST = 'waist_yaw_joint'
JOINTS = ARM + (WAIST,)
FINGERS = ('right_hand_thumb_0_joint', 'right_hand_thumb_1_joint', 'right_hand_thumb_2_joint', 'right_hand_middle_0_joint',
           'right_hand_middle_1_joint', 'right_hand_index_0_joint', 'right_hand_index_1_joint')
WRIST_BODY, PART_BODY = 'right_wrist_yaw_link', 'part_S15'
V_LIM, A_LIM = 0.85, 0.80            # rad/s, rad/s2, legs-standing limits
MARGIN, WRIST_YAW_MARGIN, WAIST_BOUND, SV_MIN = 0.05, 0.20, 0.90, 0.030
ROW_S, KNOT_S, HOLD_S = 0.01, 0.05, 2.5
WALLS = ('target_divider_D01', 'target_cheek0_1'); SHELF = ('target_row1_shelf',)
SLOT_PLATES = WALLS + SHELF + ('target_header', 'target_side1', 'target_post1_0', 'target_back')
GRASP_DEPTH_MM = 3.0                         # deepest overlap of part and named grasp links accepted as a grip (input check of W): measurement error 2 mm + 0.6 mm in the runs, rounded up
RANGE_TOL = 0.1                              # posture values may lie this far outside the joint range [rad]
MAX_SHIFT = (0.5, 0.5)                       # largest base_shift taken as a measurement [m, rad]
STOP_TOL = 0.010                             # leg 2 starts with the part front this close to the 0.20 m stop [m]
START_S = 1.0                                # rows start this long after the image
RULE_MM = dict(part_wall=10.0, part_shelf=5.0, part_other_rack=10.0, forearm_rack=5.0, rest_rack=30.0, arm_body=5.0, part_body=10.0, own_links=5.0, hand_links=5.0, wrist_links=1.0)
# Own-link rules, whatever the contact filter of the model says; direct neighbours in the chain and shapes of one link are left out:
#   own_links    hand, wrist, forearm and part to every own link, shoulder links to torso, pelvis, legs and left arm
#   hand_links   pairs inside the hand and part to hand, without the grasp contacts named by the caller (from the grip file)
#   wrist_links  two pairs one joint apart: their distance depends on the wrist joints only and the simplified shapes overlap inside the
#                joint range (open point for a real robot)
WRIST_PAIRS = (frozenset(('right_wrist_roll_link', 'right_wrist_yaw_link')), frozenset(('right_elbow_link', 'right_wrist_pitch_link')))
PLAN_TICKS, CORRECT_TICKS = 8000, 1000       # fixed simulated computing time [ms] of plan_nominal() and correct()
HAND_CHOICE_MM = 8.0


class PathRefusal(Exception):
    """No path: name of the broken rule and the two bodies (or the joint, or the name of the missing input), measured value and limit."""

    def __init__(self, rule, body_pair=None, value=None, limit=None, row=None, detail=''):
        self.rule, self.body_pair, self.value, self.limit, self.row, self.detail = rule, body_pair, value, limit, row, detail
        super().__init__('%s: %s, value %s, limit %s, row %s %s' % (rule, body_pair, value, limit, row, detail))


def rigid(R, p):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
    return T


def quat_R(q):
    return Rot.from_quat(np.asarray(q, float)[[1, 2, 3, 0]]).as_matrix()


def _scurve(ramp=0.12):
    """0 -> 1 with trapezoidal acceleration (zero speed and acceleration at both ends, ramps of the given share of the time)."""
    x = np.array([0, ramp, 0.5 - ramp, 0.5 + ramp, 1 - ramp, 1.0]); a = np.array([0, 1, 1, -1, -1, 0.0])
    f = PPoly(np.stack([np.diff(a) / np.diff(x), a[:-1]]), x).antiderivative(2); k = 1 / float(f(1.0))
    return lambda u: k * f(np.clip(u, 0.0, 1.0))


ramp01 = _scurve()


class Geometry:
    """Robot link chain, joint limits and collision shapes from the model (an MjModel or the path of its file), for the policy the one of
    arm_fk.build_arm_model_from_design(). The planner works on its own copy and its own MjData, racks at their nominal pose. A model without the needed bodies and shapes is refused by name."""

    def __init__(self, model, grasp_links):
        """grasp_links: names of the hand links that touch the part in this grip, from the grip file."""
        try:
            self.grasp_links = () if grasp_links is None or np.ndim(grasp_links) != 1 else tuple(str(n) for n in grasp_links)
            self._read(copy.copy(model) if isinstance(model, mujoco.MjModel) else mujoco.MjModel.from_xml_path(str(model)))
        except (KeyError, ValueError, TypeError, AttributeError) as e:
            raise PathRefusal('missing input', 'grasp_links' if 'grasp_links' in str(e) else 'model', detail=str(e))

    def _read(self, m):
        self.m = m
        self.d = mujoco.MjData(m)
        self.adr = np.array([m.joint(n).qposadr[0] for n in JOINTS])
        self.rng = rng = np.array([m.jnt_range[m.joint(n).id] for n in JOINTS])
        self.lo = rng[:, 0] + MARGIN; self.hi = rng[:, 1] - MARGIN
        k = ARM.index('right_wrist_yaw_joint')
        self.lo[k], self.hi[k] = rng[k, 0] + WRIST_YAW_MARGIN, rng[k, 1] - WRIST_YAW_MARGIN
        self.lo[7], self.hi[7] = max(self.lo[7], -WAIST_BOUND), min(self.hi[7], WAIST_BOUND)
        pel = m.body('pelvis').id
        self.robot_joints = [m.joint(j).name for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE
                             and m.body_rootid[m.jnt_bodyid[j]] == m.body_rootid[pel]]
        self.posture_joints = [n for n in self.robot_joints if n not in JOINTS]
        self.wrist = m.body(WRIST_BODY).id
        chain = []; b = self.wrist
        while b != pel:
            chain.append(b); b = m.body_parentid[b]
        self.chain = []; self.chain_bodies = chain[::-1]
        for b in chain[::-1]:
            assert m.body_jntnum[b] <= 1
            j = m.body_jntadr[b]; nm = m.joint(j).name if m.body_jntnum[b] else None
            self.chain.append((rigid(quat_R(m.body_quat[b]), m.body_pos[b]), nm, m.jnt_axis[j].copy() if nm else None,
                               m.jnt_pos[j].copy() if nm else None, float(m.qpos0[m.jnt_qposadr[j]]) if nm else 0.0))
        bn = lambda g: m.body(m.geom_bodyid[g]).name
        col = [g for g in range(m.ngeom) if (m.geom_contype[g] | m.geom_conaffinity[g])]
        robot = [g for g in col if m.body_rootid[m.geom_bodyid[g]] == m.body_rootid[pel]]
        self.fore = [g for g in robot if bn(g).startswith(('right_elbow', 'right_wrist', 'right_hand'))]
        self.hand = [g for g in robot if bn(g).startswith(('right_wrist_yaw', 'right_hand'))]
        self.shoulder = [g for g in robot if bn(g).startswith('right_shoulder')]
        self.trunk = [g for g in robot if g not in self.fore and g not in self.shoulder]      # torso, pelvis, legs, left arm
        self.rest = [g for g in robot if g not in self.fore]                                   # rest of the robot, shoulder included
        self.rack = [g for g in col if m.geom(g).name.startswith(('target_', 'source_'))]
        self.walls = [m.geom(n).id for n in WALLS]; self.shelf = [m.geom(n).id for n in SHELF]
        self.other = [g for g in self.rack if g not in self.walls and g not in self.shelf]
        self.part = [g for g in col if bn(g) == PART_BODY]
        self.part_body = m.body(PART_BODY).id; j = m.body_jntadr[self.part_body]
        self.part_adr = int(m.jnt_qposadr[j]) if m.body_jntnum[self.part_body] else None      # None: arm_fk model, part without a joint
        if self.part_adr is not None and m.jnt_type[j] != mujoco.mjtJoint.mjJNT_FREE or m.body_parentid[self.part_body] != 0:
            raise KeyError('%s must hang on the world, with a free joint or without a joint' % PART_BODY)

        def link(b):                                                          # bodies without a joint belong to their parent
            while b and m.body_jntnum[b] == 0:
                b = m.body_parentid[b]
            return b
        lk = {g: link(m.geom_bodyid[g]) for g in robot}; up = {b: link(m.body_parentid[b]) for b in set(lk.values())}
        near = lambda g, h: lk[g] == lk[h] or up[lk[g]] == lk[h] or up[lk[h]] == lk[g]; pair = lambda g, h: frozenset((m.body(lk[g]).name, m.body(lk[h]).name)); part, fore, hand = set(self.part), set(self.fore), set(self.hand)

        def left_out(g, h):
            if g in part:
                return h in hand
            if g in fore:
                return near(g, h) or (g in hand and h in hand) or pair(g, h) in WRIST_PAIRS
            return h in fore or h in self.shoulder or near(g, h)                 # shoulder links: to the trunk only
        table = lambda A, B, out: (A, B, np.array([[bool(out(g, h)) for h in B] for g in A]))
        self.own = table(self.part + self.fore + self.shoulder, robot, left_out)
        self.wrist_pairs = table(self.fore, self.fore, lambda g, h: pair(g, h) not in WRIST_PAIRS)
        names = sorted({bn(g) for g in self.hand if bn(g).startswith('right_hand')})
        if not self.grasp_links or not set(self.grasp_links) <= set(names):
            raise KeyError('grasp_links %s: one or more of %s expected' % (self.grasp_links, names))
        self.in_hand = table(self.part + self.hand, self.hand, lambda g, h: bn(h) in self.grasp_links if g in part else near(g, h))
        self.gname = lambda g: '%s/%s' % (bn(g), m.geom(g).name) if m.geom(g).name else bn(g)

    def place_part(self, p, quat):
        """Pose of the part for the next kinematics call: free joint, or the body frame of the private model copy."""
        if self.part_adr is None:
            self.m.body_pos[self.part_body] = p; self.m.body_quat[self.part_body] = quat
        else:
            self.d.qpos[self.part_adr:self.part_adr + 3] = p; self.d.qpos[self.part_adr + 3:self.part_adr + 7] = quat

    # ---- inputs from CAD --------------------------------------------------------------------------------------------
    def _mesh_points(self, g):
        m = self.m; T = mujoco.mjtGeom; sz = m.geom_size[g]; ty = int(m.geom_type[g])
        if ty == int(T.mjGEOM_MESH):
            k = m.geom_dataid[g]; a, n = m.mesh_vertadr[k], m.mesh_vertnum[k]; V = m.mesh_vert[a:a + n]
        elif ty == int(T.mjGEOM_BOX):
            V = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * sz
        elif ty in (int(T.mjGEOM_SPHERE), int(T.mjGEOM_CAPSULE), int(T.mjGEOM_CYLINDER)):            # sampled surface, 15 deg steps
            c, e = np.meshgrid(np.radians(np.arange(0, 360, 15)), np.radians(np.arange(0, 91, 15))); c, e = c.ravel(), e.ravel(); r = sz[0]
            if ty == int(T.mjGEOM_CYLINDER):
                cap = np.stack([r * np.cos(c), r * np.sin(c), 0 * e], 1)
            else:
                cap = r * np.stack([np.cos(e) * np.cos(c), np.cos(e) * np.sin(c), np.sin(e)], 1)
            h = 0.0 if ty == int(T.mjGEOM_SPHERE) else sz[1]; V = np.vstack([cap + [0, 0, h], cap * [1, 1, -1] - [0, 0, h]])
        else:
            raise ValueError('shape type %d of %s' % (ty, self.gname(g)))
        return V @ quat_R(m.geom_quat[g]).T + m.geom_pos[g]

    def part_points(self):
        """Part surface points in the part frame (vertices of the CAD hull pieces of the model)."""
        return np.unique(np.vstack([self._mesh_points(g) for g in self.part]), axis=0)

    def hand_pieces(self, posture):
        """Hand and wrist-yaw link collision shapes as point lists in the wrist frame for the given fingers."""
        m, d = self.m, self.d; d.qpos[:] = m.qpos0
        for n in FINGERS:
            d.qpos[m.joint(n).qposadr[0]] = posture[n]
        mujoco.mj_kinematics(m, d); Rw = d.xmat[self.wrist].reshape(3, 3); pw = d.xpos[self.wrist]; out = []
        for g in self.hand:
            b = m.geom_bodyid[g]; out.append((self._mesh_points(g) @ d.xmat[b].reshape(3, 3).T + d.xpos[b] - pw) @ Rw)
        return out

    def slot_plates(self):
        """Plates around the slot as axis-aligned boxes in the rack frame, from the nominal rack CAD."""
        m, d = self.m, self.d
        d.qpos[:] = m.qpos0; mujoco.mj_kinematics(m, d); out = {}
        for n in SLOT_PLATES:
            g = m.geom(n).id; assert m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX
            e = np.abs(d.geom_xmat[g].reshape(3, 3)) @ m.geom_size[g]
            out[n] = (d.geom_xpos[g] - e, d.geom_xpos[g] + e)
        return out

    # ---- forward kinematics of all rows at once ---------------------------------------------------------------------
    def fk(self, Q, posture, base, links=False):
        """Wrist position (K,3), rotation (K,3,3) and Jacobian (K,6,8) (world axes) for the rows of Q; links: also every chain link pose."""
        Q = np.atleast_2d(Q); K = len(Q)
        T = np.repeat(base[None], K, 0); ax = np.zeros((K, 8, 3)); an = np.zeros((K, 8, 3)); L = {}
        for body, (F, nm, axis, jp, q0) in zip(self.chain_bodies, self.chain):
            T = T @ F; L[body] = T
            if nm is None:
                continue
            j = JOINTS.index(nm) if nm in JOINTS else -1
            q = (Q[:, j] if j >= 0 else np.full(K, float(posture[nm]))) - q0
            anchor = T[:, :3, 3] + T[:, :3, :3] @ jp
            if j >= 0:
                ax[:, j] = T[:, :3, :3] @ axis; an[:, j] = anchor
            R = T[:, :3, :3] @ Rot.from_rotvec(q[:, None] * axis).as_matrix()
            T = T.copy(); T[:, :3, :3] = R; T[:, :3, 3] = anchor - R @ jp; L[body] = T
        p, R = T[:, :3, 3], T[:, :3, :3]
        J = np.concatenate([np.cross(ax, p[:, None] - an), ax], axis=2).transpose(0, 2, 1)
        return (p, R, J, L) if links else (p, R, J)

    # ---- signed distances (uncapped) --------------------------------------------------------------------------------
    def dist(self, A, B, skip=None):
        """Smallest signed distance [m] between two geom lists at the current pose and the two geoms. Pairs are left out only
        when an exact lower bound (bounding sphere to sphere / to box) shows they cannot be the smallest."""
        m, d = self.m, self.d; A = np.asarray(A); B = np.asarray(B); ft = np.zeros(6)
        xa, ra = d.geom_xpos[A], m.geom_rbound[A]; assert (ra > 0).all()
        low = np.linalg.norm(xa[:, None] - d.geom_xpos[B][None], axis=2) - ra[:, None] - m.geom_rbound[B][None]
        box = m.geom_type[B] == mujoco.mjtGeom.mjGEOM_BOX
        if box.any():
            Rb = d.geom_xmat[B[box]].reshape(-1, 3, 3)
            loc = np.einsum('bij,abi->abj', Rb, xa[:, None] - d.geom_xpos[B[box]][None])
            low[:, box] = np.maximum(low[:, box], np.linalg.norm(np.maximum(np.abs(loc) - m.geom_size[B[box]][None], 0), axis=2) - ra[:, None])
        best, pair = np.inf, (None, None)
        for k in np.argsort(low, axis=None):
            i, j = divmod(int(k), len(B))
            if low[i, j] >= best:
                break
            if skip is not None and skip[i, j]:
                continue
            v = mujoco.mj_geomDistance(m, d, int(A[i]), int(B[j]), 5.0 if not np.isfinite(best) else best, ft)
            if v < best:
                best, pair = v, (int(A[i]), int(B[j]))
        return best, pair


def ik(geo, q, posture, base, tp, tR, lo, hi, iters=40, pull=0.0):
    """Damped inverse kinematics; joints at a limit are frozen and the others solve again. pull > 0: null-space step away
    from the joint limits (gradient of (q-mid)^2 / (half^2-(q-mid)^2), grows near a limit)."""
    mid, half = (lo + hi) / 2, (hi - lo) / 2
    q = np.clip(np.asarray(q, float), lo, hi)
    for n_it in range(iters):
        p, R, J = geo.fk(q, posture, base); p, R, J = p[0], R[0], J[0]
        e = np.r_[tp - p, Rot.from_matrix(tR @ R.T).as_rotvec()]
        if np.linalg.norm(e[:3]) < 2e-5 and np.linalg.norm(e[3:]) < 1e-4 and (pull == 0 or n_it >= 8):
            break
        free = np.ones(8, bool); dq = np.zeros(8)
        for _ in range(5):
            Jf = J[:, free]; pinv = Jf.T @ np.linalg.inv(Jf @ Jf.T + 1e-7 * np.eye(6)); dq[:] = 0
            c = np.clip((q - mid) / half, -0.98, 0.98); z = np.clip(-pull * 2 * c / (1 - c * c) ** 2, -0.05, 0.05)[free]
            dq[free] = pinv @ e + z - pinv @ (Jf @ z)
            bad = free & ((q + dq < lo - 1e-9) | (q + dq > hi + 1e-9))
            if not bad.any():
                break
            q = np.where(bad, np.clip(q + dq, lo, hi), q); free &= ~bad
        q = np.clip(q + dq * min(1.0, 0.15 / max(np.abs(dq).max(), 1e-9)), lo, hi)
    p, R, _ = geo.fk(q, posture, base)
    return q, float(np.linalg.norm(tp - p[0])), float(np.linalg.norm(Rot.from_matrix(tR @ R[0].T).as_rotvec()))


class Line:
    """Target line of the part from its pose T0 to the goal (see module text)."""

    def __init__(self, T0, goal, part_pts):
        self.R0, self.p0, self.pts = T0[:3, :3].copy(), T0[:3, 3].copy(), part_pts
        self.w = Rot.from_matrix(goal['R'] @ self.R0.T).as_rotvec(); self.dp = np.array([0.0, goal['y'] - self.p0[1], goal['z'] - self.p0[2]])

    def pose(self, u, s):
        u = np.atleast_1d(u).astype(float); s = np.atleast_1d(s)
        p = self.p0 + u[:, None] * self.dp; p[:, 0] += s
        return Rot.from_rotvec(u[:, None] * self.w).as_matrix() @ self.R0, p

    def front(self, u):
        """Largest x of the part at s = 0."""
        R, p = self.pose(u, 0.0)
        return float((self.pts @ R[0][0]).max() + p[0, 0])


# ---- goal in the slot and the rule that chooses it --------------------------------------------------------------------
R_LEVEL = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])     # part level and parallel to the slot (CAD x along rack x, CAD y up)
STOP_FRONT, END_FRONT = 0.20, 0.462                              # front depth [m] at the stop and at full depth (rear end 10 mm inside)
DRIFT, MEAS_ERR = 1.5, 2.0                                       # drift budget [mm/s] per side, measurement error [mm]


def make_goal(T_now, yaw_deg, y, z):
    """Goal pose of the part: level, turned by yaw_deg about world z, part origin at y, z [m]."""
    return dict(R=Rot.from_rotvec([0, 0, np.radians(yaw_deg)]).as_matrix() @ R_LEVEL, y=float(y), z=float(z), stop_front=STOP_FRONT, end_front=END_FRONT, yaw_deg=float(yaw_deg),
                turn_deg=float(np.degrees(np.linalg.norm(Rot.from_matrix(Rot.from_rotvec([0, 0, np.radians(yaw_deg)]).as_matrix() @ R_LEVEL @ T_now[:3, :3].T).as_rotvec()))),
                side_mm=1e3 * float(y - T_now[1, 3]), height_mm=1e3 * float(z - T_now[2, 3]))


def thin_points(P, axis, width=0.010):
    """Hull vertices of every slab of the given width along axis: the only points that can be the outermost ones of a slab."""
    b = np.floor(P @ axis / width).astype(int); out = []
    for k in np.unique(b):
        V = P[b == k]; out.append(V[ConvexHull(V, qhull_options='QJ').vertices] if len(V) > 8 else V)
    return np.vstack(out)


def _profile(P, travel, slot, ahead):
    """Smallest gaps [mm] (4, travels) of the points past x = -ahead to the planes D01, cheek, shelf, header."""
    k = np.argsort(-P[:, 0]); n = np.searchsorted(-P[k, 0], travel + ahead) - 1; ok = n >= 0; n = n[ok]; g = np.full((4, len(travel)), np.inf)
    for j, v in enumerate((P[k, 1] - slot['target_divider_D01'][1][1], slot['target_cheek0_1'][0][1] - P[k, 1], P[k, 2] - slot['target_row1_shelf'][1][2], slot['target_header'][0][2] - P[k, 2])):
        g[j, ok] = 1e3 * np.minimum.accumulate(v)[n]
    return g


def choose(T_now, W, part_thin, hand_thin, slot, x0, x1, clock, yaws=np.arange(-6, 8.01, 0.5), prefer=None, max_height_mm=15.0, ds=0.01, ahead=0.02):
    """The rule for yaw, side and height of one leg: the largest smallest margin of all sides after the drift budget.
    Part and hand are moved rigidly along the goal line, front depth x0 .. x1. Margins [mm]: part gap - rule - (DRIFT * time since the
    last image + MEAS_ERR) for walls and shelf, part gap - rule for the header, hand gap - HAND_CHOICE_MM. clock = (front depths, times
    since the last image). Side: both sides equal. Height: the smallest lift (0 .. max) with which the shelf is not the smallest margin.
    Among yaw values within 0.3 mm of the best the one nearest to prefer is taken. Points only; exact distances follow in check_rows()."""
    H = np.linalg.inv(W); o = T_now[:3, 3]; table = []; x = np.append(np.arange(x0, x1 - 1e-9, ds), x1); b = DRIFT * np.interp(x, *clock) + MEAS_ERR
    for yaw in yaws:
        R = Rot.from_rotvec([0, 0, np.radians(yaw)]).as_matrix() @ R_LEVEL; P = part_thin @ R.T + o; Q = hand_thin @ (R @ H[:3, :3]).T + R @ H[:3, 3] + o; s = x - P[:, 0].max()
        g = _profile(P, s, slot, ahead); h = _profile(Q, s, slot, ahead) - HAND_CHOICE_MM
        m = np.stack([np.minimum(g[0] - RULE_MM['part_wall'] - b, h[0]), np.minimum(g[1] - RULE_MM['part_wall'] - b, h[1]), np.minimum(g[2] - RULE_MM['part_shelf'] - b, h[2]), np.minimum(g[3] - RULE_MM['part_other_rack'], h[3])])
        lo, hi, dn, up = m.min(1); side = (hi - lo) / 2; r = (hi + lo) / 2; z = float(np.clip(r - dn, 0, max_height_mm)); table.append((float(yaw), float(side), z, float(min(r, dn + z, up - z))))
    top = max(t[3] for t in table); near = [t for t in table if t[3] >= top - 0.3]; c = max(near, key=lambda t: t[3]) if prefer is None else min(near, key=lambda t: abs(t[0] - prefer))
    goal = make_goal(T_now, c[0], o[1] + 1e-3 * c[1], o[2] + 1e-3 * c[2]); goal.update(rule_margin_mm=c[3], table=table)
    return goal


def choose_goals(T_now, W, cad, latency, leg, t_x0=1.4, t_stop=3.5, t_leg2=3.2, hold_s=HOLD_S):
    """Goals of both legs. Leg 1: time since the first image, to the end of the stop. Leg 2: time since the second image at the stop."""
    f = float((cad.part_thin @ T_now[0, :3]).max() + T_now[0, 3]) if leg == 2 else STOP_FRONT
    g2 = choose(T_now, W, cad.part_thin, cad.hand_thin, cad.slot, f, END_FRONT, (np.array([f, END_FRONT]), latency + np.array([0.0, t_leg2])))
    if leg == 2:
        return {2: g2}
    clock = (np.array([-0.02, 0.0, 0.5 * STOP_FRONT, STOP_FRONT - 1e-6, STOP_FRONT]), latency + np.array([t_x0, t_x0, 0.5 * (t_x0 + t_stop), t_stop, t_stop + hold_s]))
    return {1: choose(T_now, W, cad.part_thin, cad.hand_thin, cad.slot, 0.0, STOP_FRONT, clock, prefer=g2['yaw_deg']), 2: g2}


# ---- path: one banded least-squares problem over all knots of the moving legs ------------------------------------------
class Settings:
    sp_slot, sr_slot = 1.0e-4, 5.0e-4        # wrist weights in the slot: 0.1 mm, 0.03 deg
    sp_free, sr_free = 1.0e-4, 5.0e-4        # wrist weights outside (may be loosened)
    acc = 0.25                               # acceleration weight [rad/s2]
    ref = 4.0                                # weight of the pull towards the reference joints [1/rad2]
    rest = 3.0                               # extra weight of the acceleration at the rest knots
    limit = 2.0e-3; inner = 2.0e-2           # joint limit penalty width and distance kept inside the rule limits [rad]
    sv_want, sv_width = 0.040, 1.0e-3        # smallest singular value: penalty below sv_want
    front_corr = -0.0115                     # part front when the correction is complete [m] (rule: <= -0.010)
    advance = 0.012                          # travel during the correction itself [m]
    corr2 = 0.5                              # leg 2: share of its time in which the part goes over to the goal of leg 2
    use, accept = 0.92, 0.98                 # aimed and accepted share of the speed and acceleration limits
    pull = 0.005                             # null-space pull of the warm start away from the joint limits
    jump = 0.45                              # largest joint change between two warm start samples (0.25 s) [rad]: more is an arm branch jump
    leg_max_s = 12.0                         # a phase longer than this means that the solve has failed
    iters, rounds = 12, 8


def smallest_sv(J):
    return np.linalg.svd(J[..., :7], compute_uv=False)[..., -1]


def solve_knots(geo, q0, posture, base, TP, TR, free, rests, S, Q, Qref):
    """Gauss-Newton on all knots: wrist error + acceleration + penalties for joint limits and small singular values.
    Speed is zero at the knots listed in rests (first, stops, last); q0 is fixed at knot 0. The weak pull towards Qref keeps the
    two free directions of the arm from wandering (they cost almost no acceleration on slow legs)."""
    K = len(TP); nj = 8; bw = 3 * nj - 1; dt2 = KNOT_S ** 2
    sp = np.where(free, S.sp_free, S.sp_slot); sr = np.where(free, S.sr_free, S.sr_slot)
    wt = np.concatenate([np.repeat(1 / sp[:, None], 3, 1), np.repeat(1 / sr[:, None], 3, 1)], 1)
    ia, ca = [], []                                                  # second differences; at a rest knot the neighbour is mirrored
    for k in range(K):
        if k in rests:
            for nb in (k - 1, k + 1):
                if 0 <= nb < K:
                    ia.append((k, nb, nb)); ca.append((-2.0 * S.rest, S.rest, S.rest))
        else:
            ia.append((k - 1, k, k + 1)); ca.append((1.0, -2.0, 1.0))
    ia = np.array(ia); ca = np.array(ca) / dt2 / S.acc
    band = np.zeros((3, K))                                          # lower bands of A'A, A = second difference rows
    for a in range(3):
        for b in range(3):
            lo = ia[:, a] >= ia[:, b]; np.add.at(band, (ia[lo, a] - ia[lo, b], ia[lo, b]), ca[lo, a] * ca[lo, b])
    Hacc = np.zeros((bw + 1, K * nj))
    for off in range(3):
        Hacc[off * nj] = np.repeat(band[off], nj)

    def acc_grad(Q):
        g = np.zeros_like(Q); np.add.at(g, ia, ca[:, :, None] * np.einsum('ra,raj->rj', ca, Q[ia])[:, None]); return g
    il, jl = np.tril_indices(nj); step = np.inf
    for it in range(S.iters):
        p, R, J = geo.fk(Q, posture, base)
        e = np.concatenate([TP - p, Rot.from_matrix(TR @ R.transpose(0, 2, 1)).as_rotvec()], 1)
        Jw = J * wt[:, :, None]; H = np.einsum('kia,kib->kab', Jw, Jw) + 1e-2 * np.eye(nj); g = np.einsum('kia,ki->ka', Jw, e * wt)
        over = np.maximum(Q - (geo.hi - S.inner), 0); und = np.maximum(geo.lo + S.inner - Q, 0)
        H[:, range(nj), range(nj)] += ((over > 0) | (und > 0)) / S.limit ** 2; g += (und - over) / S.limit ** 2
        sv = smallest_sv(J); low = np.where(sv < S.sv_want)[0]
        if len(low):
            h = 1e-4; Qp = np.repeat(Q[low], 7, 0); Qp[np.arange(len(Qp)), np.tile(np.arange(7), len(low))] += h
            gs = np.zeros((len(low), 8)); gs[:, :7] = (smallest_sv(geo.fk(Qp, posture, base)[2]).reshape(-1, 7) - sv[low, None]) / h
            H[low] += np.einsum('ka,kb->kab', gs, gs) / S.sv_width ** 2; g[low] += gs * ((S.sv_want - sv[low]) / S.sv_width ** 2)[:, None]
        g = g - acc_grad(Q) + S.ref * (Qref - Q); H[:, range(nj), range(nj)] += S.ref
        H[0] = np.eye(nj) * 1e12; g[0] = 1e12 * (q0 - Q[0])
        AB = Hacc.copy()
        for a, b in zip(il, jl):
            AB[a - b, np.arange(K) * nj + b] += H[:, a, b]
        D = solveh_banded(AB, g.ravel(), lower=True).reshape(K, nj); step = float(np.abs(D).max())
        Q = Q + D * min(1.0, 0.1 / max(step, 1e-12))
        if step < 2e-5:
            break
    return Q, step


def rows_of(Q, k0, k1):
    """10 ms rows of one moving leg: cubic spline through its knots with zero speed at both ends."""
    tk = np.arange(k1 - k0 + 1) * KNOT_S; c = CubicSpline(tk, Q[k0:k1 + 1], bc_type='clamped')
    t = np.arange(int(round(tk[-1] / ROW_S)) + 1) * ROW_S
    return t, c(t), c(t, 1), c(t, 2)


def _load(v, a):
    """Time factor that brings a phase to the speed and acceleration limits."""
    return max(np.abs(v).max() / V_LIM, np.sqrt(np.abs(a).max() / A_LIM))


def _ceil_knots(T):
    return max(4, int(np.ceil(T / KNOT_S - 1e-9)))


def plan(geo, q_now, posture, pelvis_pos, pelvis_quat, W, part_pts, slot, goals, legs=(1, 2), warm=None, hold_s=HOLD_S, S=Settings,
         T_first=(1.8, 3.0, 3.5), verbose=False):
    """Plan the insertion, (a) from scratch or (b) as a correction of an earlier result (warm). legs=(2,): from the stop.
    goals = {1: goal of leg 1, 2: goal of leg 2}; leg 2 goes over from the pose at the stop to its goal in the first half of its time.
    Returns dict with t, q (10 ms rows), stop_row, go_row, knots per leg and phase times. Distances: see check_rows()."""
    t0 = time.perf_counter(); q0 = np.asarray(q_now, float).copy(); base = rigid(quat_R(pelvis_quat), pelvis_pos); W = np.asarray(W, float); Wi = np.linalg.inv(W)
    if (q0 < geo.lo).any() or (q0 > geo.hi).any():
        k = int(np.argmin(np.minimum(q0 - geo.lo, geo.hi - q0)))
        return dict(ok=False, reason='start outside the joint margin: %s %.4f' % (JOINTS[k], q0[k]), rule='joint margin', pair=JOINTS[k], value=float(q0[k]), limit=float(geo.lo[k] if q0[k] < geo.lo[k] else geo.hi[k]))
    p, R, _ = geo.fk(q0, posture, base); T0 = rigid(R[0], p[0]) @ W; plane = float(slot['target_divider_D01'][0][0]); T1 = T0; f0 = ov = adv = s_stop = None
    if 1 in legs:
        L = Line(T0, goals[1], part_pts); f0, f1 = L.front(0.0), L.front(1.0); s_stop = plane + goals[1]['stop_front'] - f1; s_in = plane + S.front_corr - f1       # front at s = 0; travel to the stop and to the end of the correction
        if f0 > plane - 0.010:
            return dict(ok=False, reason='part front already past x = -0.010 m at the start: %.4f m' % f0, rule='correction outside the slot', pair=('part_S15', 'opening'), value=f0, limit=plane - 0.010)
        adv = min(S.advance, s_in - 0.0005)                                                    # negative: the part backs off while it turns
        x = np.linspace(0, 1, 2001); ov = float(np.interp((s_in - adv) / (s_stop - adv), ramp01(x), x))                    # share of the entry time before the correction ends
        Rs, ps = L.pose(1.0, s_stop); T1 = rigid(Rs[0], ps[0])                                 # part pose at the stop
    else:
        f = float((part_pts @ T0[0, :3]).max() + T0[0, 3]) - plane
        if not abs(f - goals[2]['stop_front']) <= STOP_TOL:
            return dict(ok=False, reason='leg 2 has to start at the stop, part front at %.4f m' % f, rule='leg 2 starts at the stop', pair=('part_S15', 'opening'), value=f, limit=goals[2]['stop_front'])
    L2 = Line(T1, goals[2], part_pts); s_end = plane + goals[2]['end_front'] - L2.front(1.0)

    def targets(T):
        """Part poses at all knots, the rest knots and the knots in free space."""
        Rl, pl, rests, free = [], [], [0], []
        if 1 in legs:
            Tc, Te = T[:2]; n = _ceil_knots(Tc + (1 - ov) * Te); t = np.arange(n + 1) * KNOT_S; f = t[-1] / (Tc + (1 - ov) * Te); Tc, Te = Tc * f, Te * f
            c = ramp01(t / Tc); a = adv * c + (s_stop - adv) * ramp01((t - Tc) / Te + ov); R_, p_ = L.pose(c, a); Rl.append(R_); pl.append(p_); rests.append(n); free.append(f1 + a < plane - 0.012)
        n = _ceil_knots(T[2]); y = np.linspace(0, 1, n + 1); R_, p_ = L2.pose(ramp01(y / S.corr2), s_end * ramp01(y)); k = 1 if 1 in legs else 0
        Rl.append(R_[k:]); pl.append(p_[k:]); rests.append(rests[-1] + n); free.append(np.zeros(n + 1 - k, bool))
        return np.concatenate(Rl), np.concatenate(pl), rests, np.concatenate(free)

    def resample(Kn, rests):
        """Knots of an earlier solution (list per leg) at the new number of knots, shifted to start at q0."""
        out = []
        for i, k in enumerate(Kn):
            n = rests[i + 1] - rests[i] + 1; a = np.stack([np.interp(np.linspace(0, 1, n), np.linspace(0, 1, len(k)), k[:, j]) for j in range(8)], 1); out.append(a if i == 0 else a[1:])
        Q = np.vstack(out); fade = 1 - ramp01(np.arange(len(Q)) / max(rests[1], 1))
        return Q + fade[:, None] * (q0 - Q[0])

    T = np.array(T_first if warm is None else warm['T'], float); Kn = None if warm is None else [warm['knots'][l] for l in legs]; leg_of = np.array([legs.index(l) if l in legs else -1 for l in (1, 1, 2)])
    Kref = Kn; hist = []; warm_err = 0.0; ok = False
    for r in range(S.rounds):
        Rp, pp, rests, free = targets(T); TR = Rp @ Wi[:3, :3]; TP = pp + Rp @ Wi[:3, 3]
        if Kn is None:
            idx = np.unique(np.r_[np.arange(0, len(TP), 5), rests]); q = q0.copy(); qi = []
            for k in idx:
                q, ep, _ = ik(geo, q, posture, base, TP[k], TR[k], geo.lo, geo.hi, iters=25, pull=S.pull); qi.append(q); warm_err = max(warm_err, ep)
            dq = np.abs(np.diff(np.array(qi), axis=0)); a, b = np.unravel_index(dq.argmax(), dq.shape)
            if dq[a, b] > S.jump:
                return dict(ok=False, reason='arm branch jump in the warm start: %s by %.2f rad' % (JOINTS[b], dq[a, b]), rule='arm branch jump', pair=JOINTS[b], value=float(dq[a, b]), limit=S.jump)
            Q = np.stack([np.interp(np.arange(len(TP)), idx, np.array(qi)[:, j]) for j in range(8)], 1)
            Kref = [Q[a:b + 1] for a, b in zip(rests[:-1], rests[1:])]
        else:
            Q = resample(Kn, rests)
        Q, step = solve_knots(geo, q0, posture, base, TP, TR, free, rests, S, Q, resample(Kref, rests))
        Kn = [Q[a:b + 1] for a, b in zip(rests[:-1], rests[1:])]; rows = [rows_of(Q, a, b) for a, b in zip(rests[:-1], rests[1:])]
        need = np.array([_load(v, a) for _, _, v, a in rows])                             # one time factor per leg
        hist.append(dict(T=np.round(T, 3).tolist(), need=np.round(need, 3).tolist(), step=step)); ok = bool((need ** 2 <= S.accept).all() and step < 0.005)
        if verbose:
            print('  round', r, hist[-1], flush=True)
        if ok and (need > 0.93).all():
            break
        if not np.isfinite(need).all() or (T * np.maximum(need, 1).max() > S.leg_max_s).any():
            ok = False; break                                            # warm start left the arm branch: give up instead of stretching
        if r < S.rounds - 1 and not (ok and r >= S.rounds - 3):
            T = T * np.where(leg_of >= 0, np.maximum(need / np.sqrt(S.use), 0.6)[leg_of], 1.0)
        elif ok:
            break
    nh = int(round(hold_s / ROW_S)); q = rows[0][1]; stop = go = 0
    if legs == (1, 2):
        stop = len(q) - 1; go = stop + nh; q = np.vstack([q, np.repeat(q[-1:], nh, 0), rows[1][1][1:]])
    q = q.copy(); q[0] = q0
    return dict(ok=ok, reason='' if ok else 'path solve did not settle: %s' % hist[-1], t=np.arange(len(q)) * ROW_S, q=q, stop_row=stop, go_row=go, T0=T0, T=T, knots=dict(zip(legs, Kn)),
                hist=hist, warm_err_mm=1e3 * warm_err, front_start=f0, solve_s=time.perf_counter() - t0)


def _search(*args, shares=(0.3, 0.4, 0.5), advances=(0.012, 0.018, 0.024), pulls=(0.005, 0.02, 0.001, 0.05), S=Settings, verbose=False, **kw):
    """(a) only: first a path from any of the warm starts, then plan() for a few ratios correction time : entry time and advances
    during the correction, all on the arm branch of the first one; the shortest leg 1 wins. The settings are returned with it."""
    first = None
    for pull in pulls:
        first = plan(*args, S=type('S1', (S,), dict(pull=pull)), **kw)
        if verbose:
            print('  warm start pull %.3f' % pull, first['ok'], first['reason'], flush=True)
        if first['ok']:
            break
    if not first['ok']:
        return first
    best = first; best['settings'] = S
    for adv in advances:
        for share in shares:
            S1 = type('S1', (S,), dict(advance=adv)); w = dict(first, T=np.array([share * first['T'][1], first['T'][1], first['T'][2]]))
            r = plan(*args, S=S1, warm=w, **kw)
            if verbose:
                print('  share %.2f advance %.3f' % (share, adv), r['ok'], r['reason'], 'stop at %.2f s' % r['t'][r['stop_row']] if 'q' in r else '', '%.2f s' % r['solve_s'], flush=True)
            if r['ok'] and r['stop_row'] < best['stop_row']:
                best = r; best['settings'] = S1
    return best


# ---- rule check of all rows -------------------------------------------------------------------------------------------
class Bounds:
    """Largest possible motion [mm] of the shapes between neighbouring rows. A rigid body that goes from one pose to the next moves
    each of its points by at most |shift of its centre| + 2 sin(turn / 2) * (largest distance of a point from the centre); so a
    measured distance minus the sum of these steps is a true lower bound for the rows left out."""

    def __init__(self, geo, posture, part_pts):
        m, d = geo.m, geo.d; self.geo = geo; self.c = (part_pts.min(0) + part_pts.max(0)) / 2; self.r = float(np.linalg.norm(part_pts - self.c, axis=1).max())
        d.qpos[:] = m.qpos0
        for n in geo.posture_joints:
            d.qpos[m.joint(n).qposadr[0]] = posture[n]
        mujoco.mj_kinematics(m, d); B = geo.chain_bodies

        def link_of(g):                                                       # chain link that carries the shape rigidly; None: fixed to the pelvis
            b = m.geom_bodyid[g]
            while b not in B and b != 0:
                b = m.body_parentid[b]
            return b if b in B else None

        def balls(geoms):
            out = {}
            for b in B:
                gs = [g for g in geoms if link_of(g) == b]
                if gs:
                    X = (d.geom_xpos[gs] - d.xpos[b]) @ d.xmat[b].reshape(3, 3); c = (X.min(0) + X.max(0)) / 2; out[b] = (c, float((np.linalg.norm(X - c, axis=1) + m.geom_rbound[gs]).max()))
            return out
        self.fore, self.rest = balls(geo.fore), balls(geo.rest)

    @staticmethod
    def _step(T, c, r):
        x = T[:, :3, 3] + T[:, :3, :3] @ c
        return 1e3 * (np.linalg.norm(np.diff(x, axis=0), axis=1) + r * np.linalg.norm(np.diff(T[:, :3, :3], axis=0), axis=(1, 2)) / np.sqrt(2))      # |dR| (Frobenius) = 2 sqrt2 sin(turn/2)

    def steps(self, q, posture, base, Wr):
        p, R, _, L = self.geo.fk(q, posture, base, links=True); T = np.tile(np.eye(4), (len(q), 1, 1)); T[:, :3, :3] = R; T[:, :3, 3] = p
        most = lambda balls: np.max([self._step(L[b], *v) for b, v in balls.items()], axis=0)
        return self._step(T @ Wr, self.c, self.r), most(self.fore), most(self.rest)


def set_row(geo, q8, posture, pelvis_pos, pelvis_quat, T_part):
    """Place robot and part for exact distances."""
    m, d = geo.m, geo.d; d.qpos[:] = m.qpos0; d.qpos[:3] = pelvis_pos; d.qpos[3:7] = pelvis_quat
    for n in geo.posture_joints:
        d.qpos[m.joint(n).qposadr[0]] = posture[n]
    d.qpos[geo.adr] = q8; geo.place_part(T_part[:3, 3], Rot.from_matrix(T_part[:3, :3]).as_quat()[[3, 0, 1, 2]])
    mujoco.mj_kinematics(m, d)


def check_rows(geo, q, posture, pelvis_pos, pelvis_quat, W, part_pts, every=False, groups=None, slack=1.0, rules=RULE_MM, W_rows=None):
    """Signed distances against the rules for all rows. every=False: after a distance D the next rows are left out as long as D minus
    the largest possible motion since then stays above rule + slack, so every row is either measured or bounded.
    W_rows: optional part pose in the wrist frame per row (N,4,4), for a part that drifts in the hand.
    Returns per rule: min_mm (smallest of the MEASURED rows, not the minimum of all rows unless every=True), pair, row, breaches, measured, bound_mm (true lower bound over all rows)."""
    m, d = geo.m, geo.d; base = rigid(quat_R(pelvis_quat), pelvis_pos); Wr = np.repeat(np.asarray(W, float)[None], len(q), 0) if W_rows is None else np.asarray(W_rows, float)
    bp, bf, bo = Bounds(geo, posture, part_pts).steps(q, posture, base, Wr)
    if not np.isfinite([bp, bf, bo]).all():                          # a bound that is not a number would leave rows out silently
        raise PathRefusal('missing input', 'rows', detail='joint angles, posture or part pose not finite')
    p, R, _ = geo.fk(q, posture, base); quat = Rot.from_matrix(R @ Wr[:, :3, :3]).as_quat()[:, [3, 0, 1, 2]]; tp = p + np.einsum('kij,kj->ki', R, Wr[:, :3, 3])
    d.qpos[:] = m.qpos0; d.qpos[:3] = pelvis_pos; d.qpos[3:7] = pelvis_quat
    for n in geo.posture_joints:
        d.qpos[m.joint(n).qposadr[0]] = posture[n]
    G = dict(part_wall=(geo.part, geo.walls, bp), part_shelf=(geo.part, geo.shelf, bp), part_other_rack=(geo.part, geo.other, bp), forearm_rack=(geo.fore, geo.rack, bf),
             rest_rack=(geo.rest, geo.rack, bo), arm_body=(geo.fore, geo.trunk, bf + bo), part_body=(geo.part, geo.trunk + geo.shoulder, bp + bo),
             own_links=(*geo.own[:2], np.maximum(np.maximum(bp, bf), bo) + np.maximum(bf, bo)), wrist_links=(*geo.wrist_pairs[:2], 2 * bf),
             hand_links=(*geo.in_hand[:2], 0 * bf if W_rows is None else bp + bf))                     # rigid while part and fingers stay as they are
    skip = dict(own_links=geo.own[2], wrist_links=geo.wrist_pairs[2], hand_links=geo.in_hand[2])
    G = {k: (A, B, np.r_[0, np.cumsum(b)]) for k, (A, B, b) in G.items() if groups is None or k in groups}
    nxt = {k: 0 for k in G}; out = {k: dict(min_mm=np.inf, pair=None, row=None, breaches=0, measured=0, bound_mm=np.inf) for k in G}
    for r in range(len(q)):
        due = [k for k in G if nxt[k] == r]
        if not due:
            continue
        d.qpos[geo.adr] = q[r]; geo.place_part(tp[r], quat[r]); mujoco.mj_kinematics(m, d)
        for k in due:
            A, B, c = G[k]; v, pr = geo.dist(A, B, skip.get(k)); v *= 1e3; o = out[k]; o['measured'] += 1; o['breaches'] += v < rules[k]
            if v < o['min_mm']:
                o.update(min_mm=v, pair=(geo.gname(pr[0]), geo.gname(pr[1])), row=r)
            n = r + 1 if every else max(r + 1, int(np.searchsorted(c, c[r] + v - rules[k] - slack, side='right')))
            o['bound_mm'] = min(o['bound_mm'], v - (c[min(n, len(q)) - 1] - c[r])); nxt[k] = n
    return out


def side_margins(geo, q8, posture, pelvis_pos, pelvis_quat, W):
    """Free margin [mm] above the rules at one row, exact distances: y+ cheek, y- D01, z- shelf (part) and hand to the rack (hard rule)."""
    p, R, _ = geo.fk(q8, posture, rigid(quat_R(pelvis_quat), pelvis_pos)); set_row(geo, q8, posture, pelvis_pos, pelvis_quat, rigid(R[0], p[0]) @ W); f = lambda A, n: 1e3 * geo.dist(A, [geo.m.geom(n).id])[0]
    return {'y+': f(geo.part, 'target_cheek0_1') - RULE_MM['part_wall'], 'y-': f(geo.part, 'target_divider_D01') - RULE_MM['part_wall'], 'z-': f(geo.part, 'target_row1_shelf') - RULE_MM['part_shelf'], 'hand': 1e3 * geo.dist(geo.fore, geo.rack)[0] - RULE_MM['forearm_rack']}


# ---- the two calls ----------------------------------------------------------------------------------------------------
class Cad:
    """Everything from CAD that does not change between calls: part points, thinned part and hand points, slot plates."""

    def __init__(self, geo, posture, W_nominal):
        self.part = geo.part_points(); self.slot = geo.slot_plates(); self.part_thin = thin_points(self.part, np.array([1.0, 0, 0]))
        H = np.vstack([V[ConvexHull(V, qhull_options='QJ').vertices] if len(V) > 8 else V for V in geo.hand_pieces(posture)]); self.hand_thin = thin_points(H, np.asarray(W_nominal)[:3, 0])


def path_rules(geo, r, posture, pos, quat, W, goals, S, leg, cad):
    """Joint margin, speed, acceleration, smallest_sv, wrist target. Returns None or (rule, pair, value, limit, row), and the front per row."""
    q = r['q']; base = rigid(quat_R(quat), pos); p, R, J = geo.fk(q, posture, base); Rp = R @ W[:3, :3]; tp = p + R @ W[:3, 3]; e = cad.part_thin; front = (Rp[:, 0] @ e.T).max(1) + tp[:, 0]
    mar = np.minimum(q - geo.lo, geo.hi - q); i, j = np.unravel_index(mar.argmin(), mar.shape); r.update(front=front, sv_min=float(smallest_sv(J).min()))
    if mar[i, j] < -1e-9:
        return 'joint margin', JOINTS[j], float(q[i, j]), float(geo.lo[j] if q[i, j] < geo.lo[j] else geo.hi[j]), int(i)
    qq = np.vstack([q[:1], q[:1], q, q[-1:], q[-1:]]); v = np.diff(qq, axis=0) / ROW_S; a = np.diff(v, axis=0) / ROW_S
    for tag, x, lim in (('joint speed', v, V_LIM), ('joint acceleration', a, A_LIM)):
        i, j = np.unravel_index(np.abs(x).argmax(), x.shape)
        if abs(x[i, j]) > lim:
            return tag, JOINTS[j], float(abs(x[i, j])), lim, int(max(i - 1, 0))
    if r['sv_min'] < SV_MIN:
        return 'smallest_sv', None, r['sv_min'], SV_MIN, int(smallest_sv(J).argmin())
    # part on its line: leg 1 on goal 1 once the front is past x = -0.010 m; leg 2 on the way from its start pose to goal 2, then on goal 2
    n = np.arange(len(q)); two = n >= r['go_row'] if leg == 1 else n >= 0; Wi = np.linalg.inv(W); err = np.zeros(len(q))
    if leg == 1:
        on = (front > -0.010) & ~two; g = goals[1]; tw = np.stack([tp[:, 0], np.full(len(q), g['y']), np.full(len(q), g['z'])], 1) + g['R'] @ Wi[:3, 3]; err = np.where(on, 1e3 * np.linalg.norm(p - tw, axis=1), 0)
    k0 = r['go_row']; L2 = Line(rigid(Rp[k0], tp[k0]), goals[2], cad.part); y = (n[two] - k0) / max(len(q) - 1 - k0, 1); Rl, pl = L2.pose(ramp01(y / S.corr2), tp[two, 0] - tp[k0, 0]); err[two] = 1e3 * np.linalg.norm(p[two] - (pl + Rl @ Wi[:3, 3]), axis=1)
    r['wrist_err_mm'] = float(err.max())
    if err.max() > 0.5:
        return 'wrist target in the slot', None, float(err.max()), 0.5, int(err.argmax())
    return None


def _nominal(geo, q_start, posture, pelvis_pos, pelvis_quat, W, cad=None, latency=1.0, S=Settings, verbose=False, goals=None):
    """(a) before the image, once per stand of the library: goal by the rule, path, row check. Returns the path dict."""
    c0 = time.perf_counter(); cad = cad or Cad(geo, posture, W); W = np.array(W, float); p, R, _ = geo.fk(q_start, posture, rigid(quat_R(pelvis_quat), pelvis_pos)); T = rigid(R[0], p[0]) @ W
    goals = goals or choose_goals(T, W, cad, latency, 1); r = _search(geo, q_start, posture, pelvis_pos, pelvis_quat, W, cad.part, cad.slot, goals, S=S, verbose=verbose)
    r.update(pelvis_pos=np.array(pelvis_pos, float), pelvis_quat=np.array(pelvis_quat, float), posture=dict(posture), goals=goals, W=W, cad=cad, leg=1)
    if not r['ok']:
        return r
    bad = path_rules(geo, r, posture, pelvis_pos, pelvis_quat, W, goals, r['settings'], 1, cad); o = check_rows(geo, r['q'], posture, pelvis_pos, pelvis_quat, W, cad.part); br = [(k, v['pair'], v['min_mm'], RULE_MM[k], v['row']) for k, v in o.items() if v['breaches']]
    r.update(checks=o, x0_row=int(np.argmax(r['front'] >= 0.0)), compute_s=time.perf_counter() - c0)
    if bad or br:
        r.update(ok=False, reason='rule', **dict(zip(('rule', 'pair', 'value', 'limit', 'row'), bad or br[0])))
    return r


def _correct(geo, path, base_shift, W_measured, t_image, leg=1, q_now=None, posture=None, latency=START_S, hold_s=HOLD_S, goals=None):
    """(b) after an image: corrected path for the measured stand and the measured part pose in the hand; no search over arm postures.
      path        result of nominal() for the nearest stand (leg 1), or of correct() for leg 2 at the 0.20 m stop
      base_shift  measured pelvis pose relative to the pose of the path: (dx, dy, dz, droll, dpitch, dyaw) [m, rad]
      W_measured  4x4 part pose in the wrist frame;  t_image  time stamp of the image;  latency  time from the image to row 0. All times and drift budgets count from the image to the rows, not from the compute time
      q_now, posture  encoder values; default: the joints of the path at this point and its posture
    The goals are chosen again by the same rule, because the gap of the hand depends on how the part sits in it.
    Returns ok and t, q (10 ms rows), stop_row, go_row, goals, times from the image, free margins above the rules at front x = 0 and at
    the stop (leg 2: at its start and at full depth) and the drift budget there; or ok=False with rule, pair, value, limit, row."""
    c0 = time.perf_counter(); S, cad = path['settings'], path['cad']; b = np.asarray(base_shift, float);
    pos = path['pelvis_pos'] + b[:3]; Rb = Rot.from_euler('zyx', [b[5], b[4], b[3]]).as_matrix() @ quat_R(path['pelvis_quat']); quat = Rot.from_matrix(Rb).as_quat()[[3, 0, 1, 2]]; posture = dict(posture or path['posture']); W = np.array(W_measured, float)
    q0 = np.asarray(path['q'][0 if leg == 1 else path['stop_row']] if q_now is None else q_now, float); legs = (1, 2) if leg == 1 else (2,)

    def refuse(rule, pair=None, value=None, limit=None, row=None, **kw):
        return dict(ok=False, rule=rule, pair=pair, value=value, limit=limit, row=row, compute_s=time.perf_counter() - c0, pelvis_pos=pos, pelvis_quat=quat, W=W, **kw)
    p, R, _ = geo.fk(q0, posture, rigid(Rb, pos)); T = rigid(R[0], p[0]) @ W; lat = latency
    if goals is None:
        goals = choose_goals(T, W, cad, lat, leg, path['x0_row'] * ROW_S, path['stop_row'] * ROW_S, (len(path['knots'][2]) - 1) * KNOT_S, hold_s)
    c1 = time.perf_counter(); r = plan(geo, q0, posture, pos, quat, W, cad.part, cad.slot, goals, legs=legs, warm=path, hold_s=hold_s, S=S); c2 = time.perf_counter()
    if not r['ok']:                                                            # name the rule that the unsettled path breaks, if there is one
        bad = path_rules(geo, r, posture, pos, quat, W, goals, S, leg, cad) if 'q' in r else None
        return refuse(*(bad or (r.get('rule', 'path solve'), r.get('pair'), r.get('value'), r.get('limit'))), detail=r['reason'], goals=goals)
    r.update(pelvis_pos=pos, pelvis_quat=quat, posture=posture, goals=goals, settings=S, W=W, cad=cad, leg=leg); bad = path_rules(geo, r, posture, pos, quat, W, goals, S, leg, cad)
    if bad:
        return refuse(*bad, goals=goals)
    o = check_rows(geo, r['q'], posture, pos, quat, W, cad.part)
    for k, x in o.items():
        if x['breaches']:
            return refuse(k, x['pair'], x['min_mm'], RULE_MM[k], x['row'], goals=goals)
    i0 = int(np.argmax(r['front'] >= 0.0)) if leg == 1 else 0; i1 = r['stop_row'] if leg == 1 else len(r['q']) - 1; free = [side_margins(geo, r['q'][i], posture, pos, quat, W) for i in (i0, i1)]
    comp = time.perf_counter() - c0; ts = latency; tm = [ts + i * ROW_S for i in (i0, i1)]; names = ('x0', 'stop') if leg == 1 else ('stop', 'end')
    r.update(checks=o, x0_row=i0, compute_s=comp, choice_s=c1 - c0, solve_s=c2 - c1, check_s=c0 + comp - c2, t_start_from_image=ts)
    for n, a, f in zip(names, tm, free):
        r['t_%s_from_image' % n] = a; r['free_' + n] = f; r['budget_%s_mm' % n] = DRIFT * a + MEAS_ERR
    if leg == 1:
        r['budget_stop_end_mm'] = DRIFT * (tm[1] + hold_s) + MEAS_ERR
    return r


# ---- interface --------------------------------------------------------------------------------------------------------
def _need(**kw):
    """Refuse the first input that is missing, has the wrong size or is not finite."""
    for n, (v, size) in kw.items():
        try:
            x = np.asarray(v); x = x.astype(float) if x.dtype.kind in 'fiu' else None              # no text, no truth values, no objects
        except (TypeError, ValueError):
            x = None
        if x is None or x.shape not in size or not np.isfinite(x).all():
            raise PathRefusal('missing input', n, detail='missing, not finite or not of shape %s' % ' or '.join(map(str, size)))


def _pose(name, R):
    if np.abs(R @ R.T - np.eye(3)).max() > 1e-3 or np.linalg.det(R) < 0:
        raise PathRefusal('missing input', name, detail='not a rotation')


def _inputs(geo, posture, W, name_W, quat=None, name_quat=None):
    if not isinstance(posture, dict):
        raise PathRefusal('missing input', 'posture', detail='dict joint name -> rad expected')
    known = {geo.m.joint(i).name: geo.m.jnt_range[i] for i in range(geo.m.njnt) if geo.m.jnt_limited[i]}
    for n in list(geo.posture_joints) + [n for n in posture if n not in geo.posture_joints]:       # further joints (right arm, waist yaw) are checked, not used
        _need(**{'posture ' + str(n): (posture.get(n), ((),))})
        if n not in known or not known[n][0] - RANGE_TOL <= posture[n] <= known[n][1] + RANGE_TOL:
            raise PathRefusal('missing input', 'posture ' + str(n), detail='unknown joint' if n not in known else 'outside the joint range')
    W = np.asarray(W, float); _pose(name_W, W[:3, :3])
    if np.abs(W[3] - [0, 0, 0, 1]).max() > 1e-9:
        raise PathRefusal('missing input', name_W, detail='last row is not 0 0 0 1')
    if np.abs(W[:3, 3]).max() > 1.0:
        raise PathRefusal('missing input', name_W, detail='part more than 1 m from the wrist')
    if quat is not None and abs(np.linalg.norm(quat) - 1) > 1e-3:
        raise PathRefusal('missing input', name_quat, detail='quaternion not normalised')


def _grasp(geo, posture, W):
    """The named grasp links may touch the part, not stand deep inside it (wrong W or fingers)."""
    q = 0.5 * (geo.lo + geo.hi); base = np.eye(4); p, R, _ = geo.fk(q, posture, base); set_row(geo, q, posture, base[:3, 3], np.array([1.0, 0, 0, 0]), rigid(R[0], p[0]) @ np.asarray(W, float))
    v, pr = geo.dist(geo.part, [g for g in geo.hand if geo.m.body(geo.m.geom_bodyid[g]).name in geo.grasp_links])
    if not 1e3 * v >= -GRASP_DEPTH_MM:
        raise PathRefusal('grasp_contact', (geo.gname(pr[0]), geo.gname(pr[1])), 1e3 * v, -GRASP_DEPTH_MM)


def _raise(r):
    raise PathRefusal(r.get('rule') or 'path solve', r.get('pair'), r.get('value'), r.get('limit'), r.get('row'), r.get('detail') or r.get('reason') or '')


def base_shift_of(path, pelvis_pos, pelvis_quat):
    """base_shift for correct(): measured pelvis pose against the pose of the path, rack axes: dx, dy, dz [m], droll, dpitch, dyaw [rad]
    (attitude = Rx(droll) Ry(dpitch) Rz(dyaw) times the attitude of the path)."""
    if not isinstance(path, dict) or 'pelvis_pos' not in path or 'pelvis_quat' not in path:
        raise PathRefusal('missing input', 'path', detail='result of plan_nominal() expected')
    _need(pelvis_pos=(pelvis_pos, ((3,),)), pelvis_quat=(pelvis_quat, ((4,),)))
    if abs(np.linalg.norm(pelvis_quat) - 1) > 1e-3:
        raise PathRefusal('missing input', 'pelvis_quat', detail='quaternion not normalised')
    e = Rot.from_matrix(quat_R(pelvis_quat) @ quat_R(path['pelvis_quat']).T).as_euler('zyx')
    return np.r_[np.asarray(pelvis_pos, float) - path['pelvis_pos'], e[2], e[1], e[0]]


def raw_distances(geo, r, rows):
    """Smallest signed distances [mm] of a path at the given rows, exact shapes, nothing subtracted."""
    base = rigid(quat_R(r['pelvis_quat']), r['pelvis_pos']); p, R, _ = geo.fk(r['q'][rows], r['posture'], base); one = lambda n: [geo.m.geom(n).id]
    out = {k: np.inf for k in ('part_y+', 'part_y-', 'part_z-', 'hand')}
    for k, i in enumerate(rows):
        set_row(geo, r['q'][i], r['posture'], r['pelvis_pos'], r['pelvis_quat'], rigid(R[k], p[k]) @ r['W'])
        for n, A, B in (('part_y+', geo.part, one('target_cheek0_1')), ('part_y-', geo.part, one('target_divider_D01')),
                        ('part_z-', geo.part, one('target_row1_shelf')), ('hand', geo.fore, geo.rack)):
            out[n] = min(out[n], 1e3 * float(geo.dist(A, B)[0]))
    return out


def plan_nominal(geo, q_start, posture, pelvis_pos, pelvis_quat, W):
    """Nominal path for this stand, before the image. Returns dict(path, planning_ticks, wall_ms); path is the input of correct()."""
    if not isinstance(geo, Geometry):
        raise PathRefusal('missing input', 'geo', detail='Geometry(model, grasp_links) expected')
    _need(q_start=(q_start, ((8,),)), pelvis_pos=(pelvis_pos, ((3,),)), pelvis_quat=(pelvis_quat, ((4,),)), W=(W, ((4, 4),)))
    if np.abs(pelvis_pos).max() > 100:
        raise PathRefusal('missing input', 'pelvis_pos', detail='more than 100 m from the rack')
    _inputs(geo, posture, W, 'W', pelvis_quat, 'pelvis_quat'); posture = {k: float(posture[k]) for k in geo.posture_joints}; _grasp(geo, posture, W)
    c0 = time.perf_counter(); r = _nominal(geo, np.asarray(q_start, float), posture, np.asarray(pelvis_pos, float), np.asarray(pelvis_quat, float), W)
    if not r['ok']:
        _raise(r)
    r.update(geo=geo, nominal=True)
    return dict(path=r, planning_ticks=PLAN_TICKS, wall_ms=1e3 * (time.perf_counter() - c0))


def correct(path, base_shift, W_measured, t_image, leg=1, q_now=None, posture=None, still_s=HOLD_S, t_start=None):
    """Corrected path for the measured stand and the measured part pose in the hand. still_s: planned standstill at full depth after leg 2 [s]
    (the stop after leg 1 is always 2.5 s). t_start: time of row 0 on the clock of t_image, default t_image + START_S, never earlier; a later start (retry)
    has to be given, because all times below count from the image. path: always the result of plan_nominal(), for leg 2 too. Returns
      path             dict with t (0 = first row, 10 ms), q (rows x 8, order JOINTS), stop_row, go_row, goals, pelvis_pos, pelvis_quat, W
      planning_ticks   CORRECT_TICKS (fixed slot); wall_ms: measured time of this call, for the log only
      t_to_x0_s        time from t_image to the part front at x = 0 (leg 2: None, the front is already inside)
      t_to_stop_s      time from t_image to the 0.20 m stop (leg 2: to full depth)
      t_to_stop_end_s  time from t_image to the end of the standstill of still_s after it (leg 1: the 2.5 s stop; leg 2: the standstill at full
                       depth, default 2.5 s): the time for the launch rule
      margins_mm       raw smallest signed distances over the rows of the called leg (leg 1: row 0 to the end of the stop), measured every
                       50 ms and at the last row: part_y+ to target_cheek0_1, part_y- to target_divider_D01, part_z- to target_row1_shelf,
                       hand: forearm, wrist, palm and fingers to all bodies of both racks
    or raises PathRefusal. The CALLER applies the launch rule: part - 3 mm >= 2.0 mm/s x time since t_image (standstill included) + 2 mm,
    hand - 5 mm >= 2 mm; a missing key is a refusal. q_now and posture are required for leg 2: without q_now the path would start at the nominal joints."""
    if not isinstance(path, dict) or path.get('nominal') is not True or not {'geo', 'cad', 'settings', 'knots', 'T', 'q', 'x0_row', 'stop_row', 'posture', 'pelvis_pos', 'pelvis_quat'} <= set(path):
        raise PathRefusal('missing input', 'path', detail='result of plan_nominal() expected, for leg 2 too: base_shift counts from its pelvis pose')
    geo = path['geo']
    if leg not in (1, 2):
        raise PathRefusal('missing input', 'leg', detail=repr(leg))
    _need(base_shift=(base_shift, ((6,),)), W_measured=(W_measured, ((4, 4),)), t_image=(t_image, ((),)), pelvis_pos=(path.get('pelvis_pos'), ((3,),)), pelvis_quat=(path.get('pelvis_quat'), ((4,),)))
    if np.abs(base_shift[:3]).max() > MAX_SHIFT[0] or np.abs(base_shift[3:]).max() > MAX_SHIFT[1]:
        raise PathRefusal('missing input', 'base_shift', detail='larger than %.1f m or %.1f rad' % MAX_SHIFT)
    _need(still_s=(still_s, ((),)))
    if t_start is not None:
        _need(t_start=(t_start, ((),)))
        if float(t_start) - float(t_image) < START_S - 1e-6:       # the correction itself needs this time: an earlier value is not the time of row 0
            raise PathRefusal('missing input', 't_start', value=float(t_start) - float(t_image), limit=START_S, detail='less than %.1f s after t_image' % START_S)
    if still_s < 0:
        raise PathRefusal('missing input', 'still_s', detail='negative')
    if leg == 2 or q_now is not None:
        _need(q_now=(q_now, ((8,),)))
    if leg == 2 and posture is None:
        raise PathRefusal('missing input', 'posture', detail='required for leg 2')
    posture = path['posture'] if posture is None else posture; _inputs(geo, posture, W_measured, 'W_measured'); posture = {k: posture[k] for k in geo.posture_joints}; _grasp(geo, posture, W_measured)
    r = _correct(geo, path, base_shift, W_measured, t_image, leg=leg, q_now=q_now, posture=posture, latency=START_S if t_start is None else float(t_start) - float(t_image))
    if not r['ok']:
        _raise(r)
    r['geo'] = geo; end = r['stop_row'] if leg == 1 else len(r['q']) - 1; rows = np.unique(np.r_[np.arange(0, end, 5), end]); t = float(r['t_stop_from_image'] if leg == 1 else r['t_end_from_image'])
    return dict(path=r, planning_ticks=CORRECT_TICKS, wall_ms=math.ceil(1e3 * r['compute_s']), t_to_x0_s=float(r['t_x0_from_image']) if leg == 1 else None,
                t_to_stop_s=t, t_to_stop_end_s=t + (HOLD_S if leg == 1 else float(still_s)), margins_mm=raw_distances(geo, r, rows))
