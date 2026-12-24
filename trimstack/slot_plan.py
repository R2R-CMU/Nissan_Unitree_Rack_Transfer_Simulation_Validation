"""Slot insertion planner for the part held in the right hand, robot standing still at the destination rack (stage 2 of run B). DEVELOPMENT.

Pure geometry: no clock in any decision, no environment variable, no file except the robot model that the caller names, no simulator state.
Every measured quantity is an argument; the caller supplies its own estimates (encoders, rest pose of the pelvis, wrist camera).

v18 against the first version: lean of the waist to the robot's right (waist_roll_joint) as a smooth given profile during leg 1; chain search for
the arm posture when the plain warm starts fail; solver without push at the start and with damping, away from the wrist corner; yaw ties go to
the smallest turn of the part; common height reference for both legs. Commands have nine columns (COMMAND).

    geo  = Geometry(model, grasp_links)                                            once; robot model with the nominal racks and the part
    plan = plan_nominal(geo, q_start, posture, pelvis_pos, pelvis_quat, W, row0_s, slot_s, picture_s, still_s, entry=entry)     once per stand, before the image
    r1   = correct(plan['path'], base_shift, W_measured, t_image)                  after the image at the waiting point (leg 1, rest, leg 2)
    r2   = correct(plan['path'], base_shift2, W2, t_image2, leg=2, q_now=q_stop)   after the image at the 0.20 m stop (leg 2)
entry: slot_library.load(file of the library) of the nearest stand; without it a search over arm postures starts, too long for the robot.
Both calls raise PathRefusal(rule, body_pair, value, limit, row, detail) instead of returning a path that breaks a rule. For leg 2 pass the
NOMINAL path again, never the corrected one: base_shift always counts from the pelvis pose stored in the path that is passed.

  q_start, q_now  9 commanded joint angles at rest, order COMMAND: 7 right arm joints, waist yaw, waist roll [rad]
  posture         dict joint name -> rad for every other robot hinge joint (geo.posture_joints: legs, left arm, waist roll/pitch, all fingers)
  pelvis_pos/quat pelvis pose in the rack frame [m; w x y z]; rack front plane x = 0, inside x > 0, robot left = +y
  W, W_measured   4x4 part pose in the wrist frame (right_wrist_yaw_link)
  base_shift      dx, dy, dz [m], droll, dpitch, dyaw [rad] of the measured pelvis against the path, see base_shift_of()
  t_image         time stamp of the image [s]; row 0 of the result belongs at t_start (t_image + row0_s), from the commanded joints at rest
  row0_s, slot_s, picture_s   times that the flow reserves [s]: image to row 0, share of it for correct(), 0.20 m stop to the second image (the longest
                  one it allows). No defaults. The real wait may be up to picture_max_s of the result of leg 1, see correct()

  still_s         planned standstill at full depth [s], no default: the launch rule and the goal of leg 2 count to its end, and there the lowering starts
                  (or the run ends). The caller refuses a later start by name and writes the real standstill into its record

Which check covers which time. The drift of the part counts from the image to every moment, each moment belongs to one check, none is counted twice:
                  image to start of the lowering             lowering, still_s after full depth, LOWER_S long
  shelf           launch rule, t_to_stop_end_s               none: the part is meant to reach it
  divider D01     launch rule, t_to_stop_end_s               release(): lowering_walls(), every 50 ms with its own time, and the pose at its end
  opposite wall   launch rule, t_to_stop_end_s               release(): lowering_walls()
  hand to rack    launch rule (5 + 2 mm, no drift)           release(): 5 mm at the end of the lowering in correct(), in every row with lowering=True
Leg 1 likewise from its image to row 0 of leg 2. The launch rule itself is applied by the caller, correct() gives distances and times.
Known limit: 2.0 mm/s is the rule, not a proven bound. After a walk the part front moved at 2.7 to 3.0 mm/s (single 0.3 s windows up to 4.55) in the resting hand for 5 s,
then below 1 mm/s (one recording, stand 25); after stage 1 it stayed below 2.0 mm/s (one recording). A rest test of the robot does not see this.

Computing budget: fixed numbers of solver rounds and iterations; planning_ticks is the fixed slot (PLAN_TICKS; for correct() the input slot_s), so the
simulated time does not depend on the speed of the machine. wall_ms is for the log only.

Goal of the part in the slot, one per leg, fixed in the rack frame: level, turned by yaw about world z, part origin at (y, z).
Positions of the part are always those of the origin of its body part_S15, never of a point of its front end: the frontmost vertex lies 10 mm
further towards +y in the level pose at the waiting point, the middle of the front end 4 mm further towards -y.
Target line from a part pose (R0, p0) to a goal (R1, y1, z1):
  R(u) = exp(u log(R1 R0')) R0,   p(u, s) = p0 + u (0, y1 - y0, z1 - z0) + (s, 0, 0)
  leg 1: from wrist(q_now) W; u 0 -> 1 while the part front is at x <= -0.010 m, s until the front is at 0.20 m, rest hold_s = picture_s + row0_s;
  leg 2: from the pose at the stop; s until the front is at 0.462 m (full depth), u 0 -> 1 in the first half of the time.
"""
import copy
import math
import time

import mujoco
import numpy as np
from scipy.interpolate import CubicSpline, PPoly
from scipy.linalg import solveh_banded
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.optimize import linprog
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation as Rot

from . import slot_release as SR

ARM = ('right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
       'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint')
WAIST = 'waist_yaw_joint'
JOINTS = ARM + (WAIST,)              # solved joints
LEAN = 'waist_roll_joint'            # given profile, positive = lean to the robot's right
PITCH = 'waist_pitch_joint'          # measured, stays as it is; between pelvis and arm like the two others
COMMAND = JOINTS + (LEAN,)           # columns of the commands
YAW_RELEASE = (0.0, 1.0)             # yaw range for the release [deg]: preferred for the goal of leg 2 among equally good ones
LOWER_S = 2.0                        # third goal: time of the lowering to the shelf [s]; it starts still_s after full depth
LEAN_GRID, LEAN_V, LEAN_MAX = (0.0, 0.025, 0.05, 0.075, 0.10), 0.05, 0.10      # rad above the start value, rad/s, rad
END_SV, END_WAIST, END_SOLE_MM = 0.035, 0.88, 20.0      # nominal path at full depth: smallest_sv, waist yaw [rad], best static load split [mm inside each sole]
FINGERS = ('right_hand_thumb_0_joint', 'right_hand_thumb_1_joint', 'right_hand_thumb_2_joint', 'right_hand_middle_0_joint',
           'right_hand_middle_1_joint', 'right_hand_index_0_joint', 'right_hand_index_1_joint')
WRIST_BODY, PART_BODY, SLOT = 'right_wrist_yaw_link', 'part_S15', 'D01'
V_LIM, A_LIM = 0.85, 0.80            # rad/s, rad/s2, legs-standing limits
MARGIN, WRIST_YAW_MARGIN, WAIST_BOUND, SV_MIN = 0.05, 0.20, 0.90, 0.030
ROW_S, KNOT_S = 0.01, 0.05
WALLS = ('target_divider_D01', 'target_cheek0_1'); SHELF = ('target_row1_shelf',)
SLOT_PLATES = WALLS + SHELF + ('target_header', 'target_side1', 'target_post1_0', 'target_back')
GRASP_DEPTH_MM = 3.0                         # deepest overlap of part and named grasp links accepted as a grip (input check of W): measurement error 2 mm + 0.6 mm in the runs, rounded up
RANGE_TOL = 0.1                              # posture values may lie this far outside the joint range [rad]
MAX_SHIFT = (0.5, 0.5)                       # largest base_shift taken as a measurement [m, rad]
STOP_TOL = 0.010                             # leg 2 starts with the part front this close to the 0.20 m stop [m]
RULE_MM = dict(part_wall=10.0, part_shelf=5.0, part_other_rack=10.0, forearm_rack=5.0, rest_rack=30.0, arm_body=5.0, part_body=10.0, own_links=5.0, hand_links=5.0, wrist_links=1.0)
# Own-link rules, whatever the contact filter of the model says; direct neighbours in the chain and shapes of one link are left out:
#   own_links    hand, wrist, forearm and part to every own link, shoulder links to torso, pelvis, legs and left arm
#   hand_links   pairs inside the hand and part to hand, without the grasp contacts named by the caller (from the grip file)
#   wrist_links  two pairs one joint apart: their distance depends on the wrist joints only and the simplified shapes overlap inside the
#                joint range (open point for a real robot)
WRIST_PAIRS = (frozenset(('right_wrist_roll_link', 'right_wrist_yaw_link')), frozenset(('right_elbow_link', 'right_wrist_pitch_link')))
PLAN_TICKS = 8000                            # fixed simulated computing time [ms] of plan_nominal(); the slot of correct() is an input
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


def post_at(posture, i):
    """Posture of row i: values given per row (the lean) are taken at i, all others are constant."""
    return {k: (float(v[i]) if np.ndim(v) else v) for k, v in posture.items()}


def _scurve(ramp=0.12):
    """0 -> 1 with trapezoidal acceleration (zero speed and acceleration at both ends, ramps of the given share of the time)."""
    x = np.array([0, ramp, 0.5 - ramp, 0.5 + ramp, 1 - ramp, 1.0]); a = np.array([0, 1, 1, -1, -1, 0.0])
    f = PPoly(np.stack([np.diff(a) / np.diff(x), a[:-1]]), x).antiderivative(2); k = 1 / float(f(1.0))
    return lambda u: k * f(np.clip(u, 0.0, 1.0))


ramp01 = _scurve()
_x = np.linspace(0, 1, 20001); RAMP_V = float(np.gradient(ramp01(_x), _x).max()); RAMP_A = float(np.abs(np.gradient(np.gradient(ramp01(_x), _x), _x)).max())      # largest slope and curvature of the profile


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
        self._wrist_map()

    def _read(self, m):
        self.m = m; self._sets, self._balls = {}, {}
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
        table = lambda A, B, out: (A, B, np.array([[bool(out(g, h) or (g > h and h in A and g in B and not out(h, g))) for h in B] for g in A]))      # a pair that stands in both orders is kept once
        self.own = table(self.part + self.fore + self.shoulder, robot, left_out)
        self.wrist_pairs = table(self.fore, self.fore, lambda g, h: pair(g, h) not in WRIST_PAIRS)
        names = sorted({bn(g) for g in self.hand if bn(g).startswith('right_hand')})
        if not self.grasp_links or not set(self.grasp_links) <= set(names):
            raise KeyError('grasp_links %s: one or more of %s expected' % (self.grasp_links, names))
        self.in_hand = table(self.part + self.hand, self.hand, lambda g, h: bn(h) in self.grasp_links if g in part else near(g, h))
        self.lean_adr = int(m.joint(LEAN).qposadr[0])
        self.gname = lambda g: '%s/%s' % (bn(g), m.geom(g).name) if m.geom(g).name else bn(g)

    def _wrist_map(self, n=121):
        """Distance [mm] of right_wrist_roll_link - right_wrist_yaw_link over wrist pitch and wrist yaw (it depends on these two joints only)."""
        m, d = self.m, self.d; jp, jy = ARM.index('right_wrist_pitch_joint'), ARM.index('right_wrist_yaw_joint'); self.wm_i = (jp, jy); self.wm_p, self.wm_y = (np.linspace(*self.rng[j], n) for j in (jp, jy)); pair = WRIST_PAIRS[0]
        A, B, out = self.wrist_pairs; bodies = lambda g: {m.body(b).name for b in (m.geom_bodyid[g], m.body_parentid[m.geom_bodyid[g]])}; P = [(g, h) for i, g in enumerate(A) for j, h in enumerate(B) if not out[i, j] and g < h and pair <= bodies(g) | bodies(h)]; assert P
        self.wm = np.zeros((n, n)); d.qpos[:] = m.qpos0
        for i, a in enumerate(self.wm_p):
            for k, b in enumerate(self.wm_y):
                d.qpos[self.adr[jp]], d.qpos[self.adr[jy]] = a, b; mujoco.mj_kinematics(m, d); self.wm[i, k] = 1e3 * min(mujoco.mj_geomDistance(m, d, g, h, 0.05, None) for g, h in P)

    def wrist_gap(self, Q):
        """Interpolated distance [mm] and its slope [mm/rad] over wrist pitch and yaw, for the rows of Q."""
        hp, hy = self.wm_p[1] - self.wm_p[0], self.wm_y[1] - self.wm_y[0]; a, b = (Q[:, self.wm_i[0]] - self.wm_p[0]) / hp, (Q[:, self.wm_i[1]] - self.wm_y[0]) / hy; n = len(self.wm_p) - 2
        i, k = np.clip(a.astype(int), 0, n), np.clip(b.astype(int), 0, n); u, w = a - i, b - k; f = self.wm; f00, f10, f01, f11 = f[i, k], f[i + 1, k], f[i, k + 1], f[i + 1, k + 1]
        return f00 * (1 - u) * (1 - w) + f10 * u * (1 - w) + f01 * (1 - u) * w + f11 * u * w, ((f10 - f00) * (1 - w) + (f11 - f01) * w) / hp, ((f01 - f00) * (1 - u) + (f11 - f10) * u) / hy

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
            q = (Q[:, j] if j >= 0 else np.broadcast_to(np.asarray(posture[nm], float), (K,))) - q0
            anchor = T[:, :3, 3] + T[:, :3, :3] @ jp
            if j >= 0:
                ax[:, j] = T[:, :3, :3] @ axis; an[:, j] = anchor
            R = T[:, :3, :3] @ Rot.from_rotvec(q[:, None] * axis).as_matrix()
            T = T.copy(); T[:, :3, :3] = R; T[:, :3, 3] = anchor - R @ jp; L[body] = T
        p, R = T[:, :3, 3], T[:, :3, :3]
        J = np.concatenate([np.cross(ax, p[:, None] - an), ax], axis=2).transpose(0, 2, 1)
        return (p, R, J, L) if links else (p, R, J)

    # ---- signed distances (uncapped) --------------------------------------------------------------------------------
    def dist(self, A, B, skip=None, below=np.inf):
        """Smallest signed distance [m] between two geom lists at the current pose and the two geoms. Pairs are left out only
        when an exact lower bound (bounding sphere to sphere / to box) shows they cannot be the smallest.
        below [m]: with it only a distance under this value is of interest; otherwise (below, (None, None)) may be returned."""
        m, d = self.m, self.d; key = (tuple(A), tuple(B)); st = self._sets.get(key)
        if st is None:
            A_, B_ = np.array(key[0], int), np.array(key[1], int); ra = m.geom_rbound[A_]; assert (ra > 0).all()
            box = np.flatnonzero(m.geom_type[B_] == mujoco.mjtGeom.mjGEOM_BOX); st = self._sets[key] = (A_, B_, ra[:, None] + m.geom_rbound[B_][None], ra[:, None], box, m.geom_size[B_[box]][None], np.zeros(6))
        A_, B_, rr, ra, box, size, ft = st; X = d.geom_xpos; D = X[A_][:, None] - X[B_][None]; low = np.sqrt(np.einsum('abi,abi->ab', D, D)) - rr
        if len(box):
            loc = np.maximum(np.abs(np.einsum('bij,abi->abj', d.geom_xmat[B_[box]].reshape(-1, 3, 3), D[:, box])) - size, 0); low[:, box] = np.maximum(low[:, box], np.sqrt(np.einsum('abi,abi->ab', loc, loc)) - ra)
        if skip is not None:
            low[skip] = np.inf
        best, pair = below, (None, None); f = low.ravel(); k = int(f.argmin())
        if not f[k] < best:
            return best, pair
        v = mujoco.mj_geomDistance(m, d, int(A_[k // len(B_)]), int(B_[k % len(B_)]), 5.0 if not np.isfinite(best) else best, ft)
        if v < best:
            best, pair = v, (int(A_[k // len(B_)]), int(B_[k % len(B_)]))
        near = np.flatnonzero(f < best)
        for n in near[f[near].argsort()]:
            if f[n] >= best:
                break
            if n != k:
                i, j = divmod(int(n), len(B_)); v = mujoco.mj_geomDistance(m, d, int(A_[i]), int(B_[j]), best, ft)
                if v < best:
                    best, pair = v, (int(A_[i]), int(B_[j]))
        return best, pair


def ik(geo, q, posture, base, tp, tR, lo, hi, iters=40, pull=0.0, toward=None):
    """Damped inverse kinematics; joints at a limit are frozen and the others solve again. pull > 0: null-space step away
    from the joint limits (gradient of (q-mid)^2 / (half^2-(q-mid)^2), grows near a limit). toward: null-space step to these joints instead."""
    mid, half = (lo + hi) / 2, (hi - lo) / 2
    q = np.clip(np.asarray(q, float), lo, hi)
    for n_it in range(iters):
        p, R, J = geo.fk(q, posture, base); p, R, J = p[0], R[0], J[0]
        e = np.r_[tp - p, Rot.from_matrix(tR @ R.T).as_rotvec()]
        if np.linalg.norm(e[:3]) < 2e-5 and np.linalg.norm(e[3:]) < 1e-4 and ((pull == 0 and toward is None) or n_it >= (8 if toward is None else 20)):
            break
        free = np.ones(8, bool); dq = np.zeros(8)
        for _ in range(5):
            Jf = J[:, free]; pinv = Jf.T @ np.linalg.inv(Jf @ Jf.T + 1e-7 * np.eye(6)); dq[:] = 0
            c = np.clip((q - mid) / half, -0.98, 0.98); z = (np.clip(-pull * 2 * c / (1 - c * c) ** 2, -0.05, 0.05) if toward is None else np.clip(0.5 * (toward - q), -0.05, 0.05))[free]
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
DRIFT, MEAS_ERR = 2.0, 2.0                                       # launch rule: drift [mm/s], measurement error [mm]
PART_MM, HAND_MM, HAND_LEFT = 3.0, 5.0, 2.0                      # launch rule: part - 3 mm >= 2.0 mm/s x time since the image + 2 mm, hand - 5 mm >= 2 mm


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
    return _gaps(_extremes(P), np.zeros(3), travel, slot, ahead)


def _extremes(P):
    """Points sorted by falling x: -x, and the running smallest y, -y, z, -z."""
    k = np.argsort(-P[:, 0]); Q = P[k]; return -Q[:, 0], np.minimum.accumulate(np.stack([Q[:, 1], -Q[:, 1], Q[:, 2], -Q[:, 2]]), axis=1)


def _gaps(E, o, travel, slot, ahead):
    """_profile() for the points of E = _extremes() shifted by o."""
    n = np.searchsorted(E[0] - o[0], travel + ahead) - 1; ok = n >= 0; n = n[ok]; g = np.full((4, len(travel)), np.inf)
    for j, d in enumerate((o[1] - slot['target_divider_D01'][1][1], slot['target_cheek0_1'][0][1] - o[1], o[2] - slot['target_row1_shelf'][1][2], slot['target_header'][0][2] - o[2])):
        g[j, ok] = 1e3 * (E[1][j][n] + d)
    return g


def choose(T_now, W, part_thin, hand_thin, slot, x0, x1, clock, yaws=np.arange(-6, 8.01, 0.5), max_height_mm=15.0, ds=0.01, ahead=0.02, low_mm=0.0, prefer=None, kept=None):
    """The rule for yaw, side and height of one leg: the largest smallest margin of all sides after the drift budget.
    Part and hand are moved rigidly along the goal line, front depth x0 .. x1. Margins [mm] = remainders of the launch rule: part gap - PART_MM
    - (DRIFT * time since the last image + MEAS_ERR) for walls and shelf, part gap - rule for the header, hand gap - HAND_MM - HAND_LEFT; the hand
    keeps HAND_CHOICE_MM in any case. clock = (front depths, times since the last image, standstill at the end included). Side: both sides
    equal. Height: the smallest lift (0 .. max) with which the shelf is not the smallest margin.
    low_mm: start of the height range against the present height (leg 2: height at the first image minus present height).
    Among yaw values within 0.3 mm of the best the one with the smallest turn of the part against its present pose is taken,
    first among the yaw values inside prefer = (lowest, highest) [deg] if there are any (leg 2: near the yaw for the release). Points only; exact distances follow in check_rows()."""
    H = np.linalg.inv(W); o = T_now[:3, 3]; table, first = [], []; x = np.append(np.arange(x0, x1 - 1e-9, ds), x1); b = DRIFT * np.interp(x, *clock) + MEAS_ERR
    kept = {} if kept is None else kept                                  # part points per yaw: the attitude of the goal does not depend on the measurement, only the shift o
    for yaw in yaws:
        R = Rot.from_rotvec([0, 0, np.radians(yaw)]).as_matrix() @ R_LEVEL; E = kept[yaw] = kept[yaw] if yaw in kept else _extremes(part_thin @ R.T); s = x + E[0][0] - o[0]; g = _gaps(E, o, s, slot, ahead)
        g = np.stack([g[0] - PART_MM - b, g[1] - PART_MM - b, g[2] - PART_MM - b, g[3] - RULE_MM['part_other_rack']]); lo, hi, dn, up = g.min(1)
        first.append((float(min((hi + lo) / 2, (up + dn) / 2, dn + low_mm + max_height_mm, up - low_mm)), float(yaw), R, s, g))      # the margin cannot be larger than this with any side and height: the hand only takes away
    top = -np.inf
    for most, yaw, R, s, g in sorted(first, key=lambda f: -f[0]):
        if most < top - 0.3 - 1e-9:                                      # neither the best nor within 0.3 mm of it, and all others lie lower still
            break
        Q = hand_thin @ (R @ H[:3, :3]).T + R @ H[:3, 3] + o; h = _profile(Q, s, slot, ahead); f = h.min(1) - HAND_CHOICE_MM - 0.1      # f: what the hand has above its hard distance (0.1 mm: points against exact shapes)
        lo, hi, dn, up = np.minimum(g, h - HAND_MM - HAND_LEFT).min(1); within = lambda x, a, b: min(max(x, -a), b) if a + b >= 0 else (b - a) / 2; side = within((hi - lo) / 2, f[0], f[1]); r = min(lo + side, hi - side); z = float(np.clip(within(r - dn, f[2], f[3]), low_mm, low_mm + max_height_mm))      # not enough room for the hand: half the shortage on each side
        table.append((yaw, float(side), z, float(min(r, dn + z, up - z, *(100 * v for v in (f[0] + side, f[1] - side, f[2] + z, f[3] - z) if v < -1e-9))))); top = max(top, table[-1][3])
    table.sort(); near = [t for t in table if t[3] >= top - 0.3]; c = min([t for t in near if prefer and prefer[0] <= t[0] <= prefer[1]] or near, key=lambda t: make_goal(T_now, t[0], 0.0, 0.0)['turn_deg'])
    goal = make_goal(T_now, c[0], o[1] + 1e-3 * c[1], o[2] + 1e-3 * c[2]); goal.update(rule_margin_mm=c[3], table=table)
    return goal


def choose_goals(T_now, W, cad, latency, leg, hold_s, still_s, t_x0=1.4, t_stop=3.5, t_leg2=3.2, z_ref=None):
    """Goals of both legs. latency: image to row 0, hold_s: length of the 0.20 m stop, still_s: standstill at full depth; t_x0, t_stop, t_leg2: expected movement times from row 0 (a
    correction gives those of its nominal path), they weigh the sides of the goal choice only, the launch rule is applied to the real times. Leg 1: time since the first image, to the end of the stop. Leg 2: time since the second image at the stop, to the end of
    the standstill still_s at full depth."""
    f = float((cad.part_thin @ T_now[0, :3]).max() + T_now[0, 3]) if leg == 2 else STOP_FRONT
    g2 = choose(T_now, W, cad.part_thin, cad.hand_thin, cad.slot, f, END_FRONT, (np.array([f, END_FRONT - 1e-6, END_FRONT]), latency + np.array([0.0, t_leg2, t_leg2 + still_s])), low_mm=0.0 if z_ref is None else 1e3 * (z_ref - T_now[2, 3]), prefer=YAW_RELEASE, kept=cad.kept)
    if leg == 2:
        return {2: g2}
    clock = (np.array([-0.02, 0.0, 0.5 * STOP_FRONT, STOP_FRONT - 1e-6, STOP_FRONT]), latency + np.array([t_x0, t_x0, 0.5 * (t_x0 + t_stop), t_stop, t_stop + hold_s]))
    return {1: choose(T_now, W, cad.part_thin, cad.hand_thin, cad.slot, 0.0, STOP_FRONT, clock, kept=cad.kept), 2: g2}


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
    avoid_width = 0.05                       # distance rules in the solve: penalty width [mm]
    gap_want, gap_width = 1.6, 0.05          # wrist links: penalty below this distance [mm] (rule: 1 mm)
    shifts = 5                               # first rounds in which the time is distributed along the legs by the need of the joints
    iters, rounds, extra = 12, 12, 40        # extra: more iterations once the solver has to be damped


def smallest_sv(J):
    return np.linalg.svd(J[..., :7], compute_uv=False)[..., -1]


def solve_knots(geo, q0, posture, base, TP, TR, free, rests, S, Q, Qref, avoid=()):
    """Gauss-Newton on all knots: wrist error + acceleration + penalties for joint limits and small singular values.
    Speed is zero at the knots listed in rests (first, stops, last); q0 is fixed at knot 0. The weak pull towards Qref keeps the
    two free directions of the arm from wandering (they cost almost no acceleration on slow legs).
    avoid: linear distance rules (knot, gradient [mm/rad], value): gradient @ joints of that knot has to stay above the value."""
    K = len(TP); ak = np.array([a[0] for a in avoid], int); ag = np.array([a[1] for a in avoid]).reshape(-1, 8); ac = np.array([a[2] for a in avoid]); nj = 8; bw = 3 * nj - 1; dt2 = KNOT_S ** 2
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
    il, jl = np.tril_indices(nj); step = np.inf; damp, Dp, prev, n_max, it = 1.0, None, np.inf, S.iters, 0
    lo, hi = geo.lo.copy(), geo.hi.copy(); lo[7], hi[7] = max(lo[7], 0.002 - S.inner - END_WAIST), min(hi[7], END_WAIST - 0.002 + S.inner)      # waist yaw: push back starts just below the limit for full depth
    near = np.maximum(S.inner - np.minimum(q0 - lo, hi - q0), 0); inner = S.inner - near * (1 - ramp01(np.arange(K) / max(rests[1], 1)))[:, None]      # start inside the band: no push at the start
    while it < n_max:
        it += 1
        p, R, J = geo.fk(Q, posture, base)
        e = np.concatenate([TP - p, Rot.from_matrix(TR @ R.transpose(0, 2, 1)).as_rotvec()], 1)
        Jw = J * wt[:, :, None]; H = np.einsum('kia,kib->kab', Jw, Jw) + 1e-2 * np.eye(nj); g = np.einsum('kia,ki->ka', Jw, e * wt)
        over = np.maximum(Q - (hi - inner), 0); und = np.maximum(lo + inner - Q, 0)
        H[:, range(nj), range(nj)] += ((over > 0) | (und > 0)) / S.limit ** 2; g += (und - over) / S.limit ** 2
        sv = smallest_sv(J); low = np.where(sv < S.sv_want)[0]
        if len(low):
            h = 1e-4; Qp = np.repeat(Q[low], 7, 0); Qp[np.arange(len(Qp)), np.tile(np.arange(7), len(low))] += h
            gs = np.zeros((len(low), 8)); gs[:, :7] = (smallest_sv(geo.fk(Qp, {n: (np.repeat(v[low], 7) if np.ndim(v) else v) for n, v in posture.items()}, base)[2]).reshape(-1, 7) - sv[low, None]) / h
            H[low] += np.einsum('ka,kb->kab', gs, gs) / S.sv_width ** 2; g[low] += gs * ((S.sv_want - sv[low]) / S.sv_width ** 2)[:, None]
        gap, dp, dy = geo.wrist_gap(Q); c = gap < S.gap_want
        if c.any():                                                      # away from the corner of wrist pitch and yaw where the two wrist links meet
            a, b = geo.wm_i; r = np.where(c, S.gap_want - gap, 0) / S.gap_width ** 2; x = c / S.gap_width ** 2; g[:, a] += r * dp; g[:, b] += r * dy; H[:, a, a] += x * dp * dp; H[:, b, b] += x * dy * dy; H[:, a, b] += x * dp * dy; H[:, b, a] += x * dp * dy
        if len(ak):
            m = np.maximum(ac - np.einsum('ij,ij->i', ag, Q[ak]), 0); c = m > 0; np.add.at(g, ak[c], ag[c] * (m[c] / S.avoid_width ** 2)[:, None]); np.add.at(H, ak[c], np.einsum('ia,ib->iab', ag[c], ag[c]) / S.avoid_width ** 2)
        g = g - acc_grad(Q) + S.ref * (Qref - Q); H[:, range(nj), range(nj)] += S.ref
        H[0] = np.eye(nj) * 1e12; g[0] = 1e12 * (q0 - Q[0])
        AB = Hacc.copy()
        for a, b in zip(il, jl):
            AB[a - b, np.arange(K) * nj + b] += H[:, a, b]
        D = solveh_banded(AB, g.ravel(), lower=True).reshape(K, nj); step = float(np.abs(D).max())
        if it > 4 and Dp is not None and (D * Dp).sum() < 0 and step > 0.5 * prev:                # jumps between two states: smaller steps, more of them
            damp = max(0.5 * damp, 1 / 64); n_max = S.iters + S.extra
        Dp, prev = D, step; Q = Q + D * (damp * min(1.0, 0.1 / max(step, 1e-12)))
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


FINE = np.linspace(0, 1, 401)


def time_shift(tau, t, v, a, v_lim, a_lim, aim=0.93):
    """New time distribution of a leg after a solve: the local time is scaled by the local need of the joints, so that the arm is fast wherever
    speed and acceleration allow it. tau: share of the time at which each share of the path (FINE) is reached. Returns new tau, factor for the time."""
    wide = 0.18 * (len(FINE) - 1) / t[-1]                              # smoothing over 0.18 s: a shorter change of the speed costs acceleration itself
    at = np.interp(t / t[-1], tau, FINE); loc = np.maximum(np.abs(v).max(1) / v_lim, np.sqrt(np.abs(a).max(1) / a_lim)); loc = np.interp(FINE, at, maximum_filter1d(loc, 15))
    w = np.maximum(np.gradient(tau, FINE), 0.05) * np.clip(gaussian_filter1d(loc, wide, mode='nearest') / aim, 0.6, 1.8) ** 0.7; w = gaussian_filter1d(w, wide / 2, mode='nearest'); new = np.r_[0, np.cumsum((w[1:] + w[:-1]) / 2)] / (len(FINE) - 1)
    return new / new[-1], float(new[-1])


def _ceil_knots(T):
    return max(4, int(np.ceil(T / KNOT_S - 1e-9)))


def plan(geo, q_now, posture, pelvis_pos, pelvis_quat, W, part_pts, slot, goals, legs=(1, 2), warm=None, *, hold_s, S=Settings,
         T_first=(1.8, 3.0, 3.5), verbose=False, lean=0.0, way=None, probe=False, start_pose=None):
    """Plan the insertion, (a) from scratch or (b) as a correction of an earlier result (warm). legs=(2,): from the stop.
    goals = {1: goal of leg 1, 2: goal of leg 2}; leg 2 goes over from the pose at the stop to its goal in the first half of its time.
    lean: change of waist_roll_joint during leg 1 [rad], value of posture at the start. way: (knot numbers, joints) from arm_way() as warm start;
    probe: only return the target poses of the knots for arm_way(); start_pose: part pose at the start for it, instead of the one of q_now.
    Returns dict with t, q (10 ms rows), stop_row, go_row, knots per leg and phase times. Distances: see check_rows()."""
    t0 = time.perf_counter(); q0 = np.asarray(q_now, float).copy(); base = rigid(quat_R(pelvis_quat), pelvis_pos); W = np.asarray(W, float); Wi = np.linalg.inv(W); roll0 = float(posture[LEAN]); assert lean == 0 or 1 in legs
    if (q0 < geo.lo).any() or (q0 > geo.hi).any():
        k = int(np.argmin(np.minimum(q0 - geo.lo, geo.hi - q0)))
        return dict(ok=False, reason='start outside the joint margin: %s %.4f' % (JOINTS[k], q0[k]), rule='joint margin', pair=JOINTS[k], value=float(q0[k]), limit=float(geo.lo[k] if q0[k] < geo.lo[k] else geo.hi[k]))
    p, R, _ = geo.fk(q0, posture, base); T0 = rigid(R[0], p[0]) @ W if start_pose is None else np.asarray(start_pose, float); plane = float(slot['target_divider_D01'][0][0]); T1 = T0; f0 = ov = adv = s_stop = None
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
        Rl, pl, rests, free, roll = [], [], [0], [], []
        if 1 in legs:
            Tc, Te = T[:2]; n = _ceil_knots(Tc + (1 - ov) * Te); t = np.arange(n + 1) * KNOT_S; f = t[-1] / (Tc + (1 - ov) * Te); t_ = t; t = t[-1] * np.interp(t / t[-1], tau[1], FINE); Tc, Te = Tc * f, Te * f
            c = ramp01(t / Tc); a = adv * c + (s_stop - adv) * ramp01((t - Tc) / Te + ov); R_, p_ = L.pose(c, a); Rl.append(R_); pl.append(p_); rests.append(n); free.append(f1 + a < plane - 0.012); roll.append(roll0 + lean * ramp01(t_ / t_[-1]))
        n = _ceil_knots(T[2]); y = np.interp(np.linspace(0, 1, n + 1), tau[2], FINE); R_, p_ = L2.pose(ramp01(y / S.corr2), s_end * ramp01(y)); k = 1 if 1 in legs else 0
        Rl.append(R_[k:]); pl.append(p_[k:]); rests.append(rests[-1] + n); free.append(np.zeros(n + 1 - k, bool)); roll.append(np.full(n + 1 - k, roll0 + lean))
        return np.concatenate(Rl), np.concatenate(pl), rests, np.concatenate(free), posture if lean == 0 else dict(posture, **{LEAN: np.concatenate(roll)})

    def resample(Kn, rests):
        """Knots of an earlier solution (list per leg) at the new number of knots, shifted to start at q0."""
        out = []
        for i, k in enumerate(Kn):
            n = rests[i + 1] - rests[i] + 1; a = np.stack([np.interp(np.linspace(0, 1, n), np.linspace(0, 1, len(k)), k[:, j]) for j in range(8)], 1); out.append(a if i == 0 else a[1:])
        Q = np.vstack(out); fade = 1 - ramp01(np.arange(len(Q)) / max(rests[1], 1))
        return Q + fade[:, None] * (q0 - Q[0])

    T = np.array(T_first if warm is None else warm['T'], float); Kn = None if warm is None else [warm['knots'][l] for l in legs]; leg_of = np.array([legs.index(l) if l in legs else -1 for l in (1, 1, 2)])
    Kref = Kn; hist = []; warm_err = 0.0; ok = False; tau = dict(warm['tau']) if warm is not None else {1: FINE, 2: FINE}; shifts = S.shifts if warm is None else 0; best = {}
    for r in range(S.rounds):
        Rp, pp, rests, free, pk = targets(T); TR = Rp @ Wi[:3, :3]; TP = pp + Rp @ Wi[:3, 3]
        if probe:
            return dict(ok=True, TP=TP, TR=TR, rests=rests, posture=pk, base=base, W=W)
        if Kn is None and way is not None:                                    # the found chain itself
            Q = np.stack([np.interp(np.arange(len(TP)), way[0], way[1][:, j]) for j in range(8)], 1); Kref = [Q[a:b + 1] for a, b in zip(rests[:-1], rests[1:])]
        elif Kn is None:
            idx = np.unique(np.r_[np.arange(0, len(TP), 5), rests]); q = q0.copy(); qi = []
            for k in idx:
                q, ep, _ = ik(geo, q, post_at(pk, k), base, TP[k], TR[k], geo.lo, geo.hi, iters=25, pull=S.pull); qi.append(q); warm_err = max(warm_err, ep)
            dq = np.abs(np.diff(np.array(qi), axis=0)); a, b = np.unravel_index(dq.argmax(), dq.shape)
            if dq[a, b] > S.jump:
                return dict(ok=False, reason='arm branch jump in the warm start: %s by %.2f rad' % (JOINTS[b], dq[a, b]), rule='arm branch jump', pair=JOINTS[b], value=float(dq[a, b]), limit=S.jump)
            Q = np.stack([np.interp(np.arange(len(TP)), idx, np.array(qi)[:, j]) for j in range(8)], 1)
            Kref = [Q[a:b + 1] for a, b in zip(rests[:-1], rests[1:])]
        else:
            Q = resample(Kn, rests)
        Q, step = solve_knots(geo, q0, pk, base, TP, TR, free, rests, S, Q, resample(Kref, rests))
        Kn = [Q[a:b + 1] for a, b in zip(rests[:-1], rests[1:])]; rows = [rows_of(Q, a, b) for a, b in zip(rests[:-1], rests[1:])]
        need = np.array([_load(v, a) for _, _, v, a in rows])                             # one time factor per leg
        if lean:
            T1 = rests[1] * KNOT_S; need[0] = max(need[0], abs(lean) * RAMP_V / T1 / LEAN_V, np.sqrt(abs(lean) * RAMP_A / T1 ** 2 / A_LIM))
        hist.append(dict(T=np.round(T, 3).tolist(), need=np.round(need, 3).tolist(), step=step)); ok = bool((need ** 2 <= S.accept).all() and step < 0.005)
        if verbose:
            print('  round', r, hist[-1], flush=True)
        if r < shifts and np.isfinite(need).all():
            for i, l in enumerate(legs):                                       # every leg keeps its fastest round
                full = rests[i + 1] - rests[i]; best[l] = min(best.get(l, (np.inf,)), (full * need[i], r, tau[l], T[leg_of == i] * need[i] / np.sqrt(S.use)), key=lambda x: x[0]); tau[l], g = time_shift(tau[l], rows[i][0], rows[i][2], rows[i][3], V_LIM, A_LIM); T = np.where(leg_of == i, T * g, T)
                if r == shifts - 1:
                    tau[l] = best[l][2]; T[leg_of == i] = best[l][3]
            continue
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
    q = q.copy(); q[0] = q0; lean_rows = np.full(len(q), roll0 + lean)
    if lean:
        lean_rows[:stop + 1] = roll0 + lean * ramp01(np.arange(stop + 1) / stop)
    return dict(ok=ok, reason='' if ok else 'path solve did not settle: %s' % hist[-1], t=np.arange(len(q)) * ROW_S, q=q, stop_row=stop, go_row=go, T0=T0, T=T, knots=dict(zip(legs, Kn)), tau=tau, lean=float(lean), lean_rows=lean_rows, need=need.tolist(), row_posture=posture if lean == 0 else dict(posture, **{LEAN: lean_rows}),
                hist=hist, warm_err_mm=1e3 * warm_err, front_start=f0, solve_s=time.perf_counter() - t0)


def close_pairs(geo, Q, posture, base, W, groups=('own_links', 'wrist_links', 'hand_links', 'arm_body', 'forearm_rack'), reach=3.0, want=1.0, rules=RULE_MM, step=1):
    """Distance rules near the postures Q (knots x 8) as linear conditions for solve_knots(avoid=...): for every pair of links closer than rule +
    reach [mm]: (knot, gradient, value) for a distance of at least rule + want. posture: scalars."""
    out = []; pos, quat = base[:3, 3], Rot.from_matrix(base[:3, :3]).as_quat()[[3, 0, 1, 2]]; p, R, _ = geo.fk(Q, posture, base); T = np.tile(np.eye(4), (len(Q), 1, 1)); T[:, :3, :3], T[:, :3, 3] = R, p; T = T @ W
    sets = dict(own_links=(*geo.own[:2], geo.own[2]), wrist_links=(*geo.wrist_pairs[:2], geo.wrist_pairs[2]), hand_links=(*geo.in_hand[:2], geo.in_hand[2]), arm_body=(geo.fore, geo.trunk, None), forearm_rack=(geo.fore, geo.rack, None))
    for k in range(0, len(Q), step):
        set_row(geo, Q[k], posture, pos, quat, T[k])
        for g in groups:
            v, pr = geo.dist(*sets[g])
            if 1e3 * v < rules[g] + reach:
                f = np.zeros(8); h = 2e-3
                for j in range(8):
                    x = []
                    for sgn in (1, -1):
                        q = Q[k].copy(); q[j] += sgn * h; pp, RR, _ = geo.fk(q, posture, base); set_row(geo, q, posture, pos, quat, rigid(RR[0], pp[0]) @ W); x.append(1e3 * geo.dist([pr[0]], [pr[1]])[0])
                    f[j] = (x[0] - x[1]) / (2 * h)
                set_row(geo, Q[k], posture, pos, quat, T[k])
                if np.linalg.norm(f) > 1.0:
                    out.append((k, f, float(f @ Q[k] + rules[g] + want - 1e3 * v)))
    return out


def _ik_many(geo, Q, post, base, G, iters=50):
    """Inverse kinematics of many start values at once; returns the joints, which of them reached the pose, and their smallest_sv."""
    lo, hi = geo.lo, geo.hi
    for _ in range(iters):
        p, R, J = geo.fk(Q, post, base); e = np.concatenate([G[:3, 3] - p, Rot.from_matrix(G[:3, :3] @ np.swapaxes(R, 1, 2)).as_rotvec()], 1); fr = np.ones(Q.shape, bool)
        for _ in range(3):
            Jf = J * fr[:, None, :]; dq = np.einsum('kji,kj->ki', Jf, np.linalg.solve(Jf @ np.swapaxes(Jf, 1, 2) + 1e-6 * np.eye(6), e[:, :, None])[:, :, 0]); bad = fr & ((Q + dq < lo - 1e-9) | (Q + dq > hi + 1e-9))
            if not bad.any():
                break
            fr &= ~(bad & ((Q <= lo + 1e-6) | (Q >= hi - 1e-6)))
        Q = np.clip(Q + dq * np.minimum(1, 0.25 / np.maximum(np.abs(dq).max(1), 1e-9))[:, None], lo, hi)
    p, R, J = geo.fk(Q, post, base)
    return Q, (np.linalg.norm(G[:3, 3] - p, axis=1) < 2e-4) & (np.linalg.norm(Rot.from_matrix(G[:3, :3] @ np.swapaxes(R, 1, 2)).as_rotvec(), axis=1) < 1e-3), smallest_sv(J)


def sole_split(geo):
    """Placed state: largest e [mm] such that some load split (each foot 30 to 70 %) and pressure points e inside each sole carry the mass
    centre of robot and part (statics, linear program). Torque limits are left to the balance law."""
    m, d = geo.m, geo.d; H = []
    for side in ('left', 'right'):
        P = np.vstack([geo._mesh_points(g) @ d.xmat[m.geom_bodyid[g]].reshape(3, 3).T + d.xpos[m.geom_bodyid[g]] for g in geo.trunk if m.body(m.geom_bodyid[g]).name == side + '_ankle_roll_link']); H.append(ConvexHull(P[P[:, 2] < P[:, 2].min() + 0.006][:, :2]))
    mujoco.mj_comPos(m, d); i = [m.body('pelvis').id, m.body('part_S15').id]; M = m.body_subtreemass[i]; c = (d.subtree_com[i[0]] * M[0] + d.subtree_com[i[1]] * M[1])[:2] / M.sum(); top = -np.inf
    A = np.vstack([np.hstack([np.zeros((len(h.equations), 2 * j)), h.equations[:, :2], np.zeros((len(h.equations), 2 - 2 * j)), np.ones((len(h.equations), 1))]) for j, h in enumerate(H)]); b = -np.r_[H[0].equations[:, 2], H[1].equations[:, 2]]
    for a in np.linspace(0.3, 0.7, 17):
        x = linprog([0, 0, 0, 0, -1], A_ub=A, b_ub=b, A_eq=np.array([[a, 0, 1 - a, 0, 0], [0, a, 0, 1 - a, 0]]), b_eq=c, bounds=[(None, None)] * 5)
        if x.success:
            top = max(top, 1e3 * x.x[4])
    return top


def arm_way(geo, q0, pr, rules, ways=3, n_random=500, seed=7, stations=(16, 9), step_max=0.6):
    """Chains of arm postures from q0 to an allowed posture at full depth, over stations of the target path pr = plan(probe=True).
    At every station many postures are solved from random starts (fixed seed); the chain with the smallest sum of squared joint changes is
    found by dynamic programming and refined by sampling around it. No joint changes by more than step_max [rad] between two stations, and the
    posture half way has to exist with smallest_sv >= SV_MIN near the mean of the two: a change of the arm branch hidden in one step is refused. Allowed at full depth: smallest_sv >= END_SV, |waist yaw| <= END_WAIST,
    distances, own links, load split >= END_SOLE_MM. Yields (knot numbers, joints)."""
    rng = np.random.default_rng(seed); r = pr['rests']; st = np.unique(np.round(np.r_[np.linspace(0, r[1], stations[0] + 1), np.linspace(r[1], r[2], stations[1] + 1)]).astype(int)); n = len(st); G = [rigid(pr['TR'][k], pr['TP'][k]) for k in st]; P = [post_at(pr['posture'], k) for k in st]
    tested = {}; pos, quat = pr['base'][:3, 3], Rot.from_matrix(pr['base'][:3, :3]).as_quat()[[3, 0, 1, 2]]

    def allowed(i, q):
        """Distance rules at one station, at the last one also the load split."""
        key = (i, q.tobytes())
        if key not in tested:
            set_row(geo, q, P[i], pos, quat, G[i] @ pr['W']); skip = dict(own_links=geo.own[2], wrist_links=geo.wrist_pairs[2], hand_links=geo.in_hand[2]); v = True
            for k, A, B in (('forearm_rack', geo.fore, geo.rack), ('own_links', *geo.own[:2]), ('wrist_links', *geo.wrist_pairs[:2]), ('arm_body', geo.fore, geo.trunk), ('rest_rack', geo.rest, geo.rack), ('part_body', geo.part, geo.trunk + geo.shoulder)):
                if 1e3 * geo.dist(A, B, skip.get(k))[0] < (HAND_CHOICE_MM if k == 'forearm_rack' else rules[k] + (0.2 if k == 'wrist_links' else 0)):
                    v = False; break
            tested[key] = v and (i < n - 1 or sole_split(geo) >= END_SOLE_MM)
        return tested[key]

    cut = {}

    def open_edge(i, a, b):
        """Posture half way between station i - 1 (joints a) and i (joints b)."""
        key = (i, a.tobytes(), b.tobytes())
        if key not in cut:
            k = (st[i - 1] + st[i]) // 2; m_ = 0.5 * (a + b); Q, hit, sv = _ik_many(geo, m_[None], post_at(pr['posture'], k), pr['base'], rigid(pr['TR'][k], pr['TP'][k]), 40)
            cut[key] = bool(hit[0] and sv[0] >= SV_MIN + 0.001 and np.abs(Q[0] - m_).max() <= 0.5 * np.abs(a - b).max() + 0.1)
        return cut[key]

    def solve(i, Q0):
        Q, hit, sv = _ik_many(geo, Q0, P[i], pr['base'], G[i], 40); ok = hit & (sv >= (END_SV + 0.001 if i == n - 1 else SV_MIN + 0.002)) & (np.abs(Q[:, 7]) <= (END_WAIST - 0.002 if i == n - 1 else WAIST_BOUND - 0.001)); return Q[ok], sv[ok]

    def chain(N):
        """Best chain through the node lists [(joints, sv)]; nodes that break a distance rule are taken out until the chain holds."""
        N = [(Q.copy(), 0.02 * (np.maximum(0.045 - sv, 0) / 0.01) ** 2) for Q, sv in N]
        shut = [np.zeros((len(A[0]), len(B[0])), bool) for A, B in zip(N[:-1], N[1:])]
        for _ in range(400):
            c = N[0][1].copy(); back = []
            for (A, _a), (B, cb), no in zip(N[:-1], N[1:], shut):
                if len(A) == 0 or len(B) == 0:
                    return None
                d_ = np.abs(A[:, None] - B[None]); e = np.where((d_.max(2) > step_max) | no, np.inf, (d_ ** 2).sum(2)) + c[:, None]; j = e.argmin(0); back.append(j); c = e[j, np.arange(len(B))] + cb
            k = int(c.argmin())
            if not np.isfinite(c[k]):
                return None
            X = [k]
            for j in back[::-1]:
                X.append(int(j[X[-1]]))
            X = X[::-1]; bad = [i for i in range(1, n) if not allowed(i, N[i][0][X[i]])]
            for i in bad:                                                   # with the neighbourhood of the bad posture
                near = np.abs(N[i][0] - N[i][0][X[i]]).max(1) <= 0.02; shut[i - 1][:, near] = True
            for i in range(1, n) if not bad else ():
                if not open_edge(i, N[i - 1][0][X[i - 1]], N[i][0][X[i]]):
                    shut[i - 1][X[i - 1], X[i]] = True; bad.append(i)
            if not bad:
                return np.array([N[i][0][X[i]] for i in range(n)]), float(c[k])
        return None
    start = (q0[None], np.array([1.0])); base_nodes = [start]; prev = np.zeros((0, 8))
    for i in range(1, n):
        Q0 = np.vstack([geo.lo + rng.random((n_random, 8)) * (geo.hi - geo.lo), prev, q0[None]]); Q, sv = solve(i, Q0); base_nodes.append((Q, sv)); prev = Q[rng.permutation(len(Q))[:300]]
    for _ in range(ways):
        w = chain(base_nodes)
        for sig in (0.3, 0.15, 0.08, 0.04):
            if w is None:
                break
            N = [start]
            for i in range(1, n):
                Q, sv = solve(i, np.clip(np.vstack([w[0][i]] + [w[0][k] + rng.normal(0, sig, (70, 8)) for k in {max(i - 1, 0), i, min(i + 1, n - 1)}]), geo.lo, geo.hi)); N.append((np.vstack([Q, w[0][i][None]]), np.r_[sv, 0.045]))
            w = chain(N) or w
        if w is None:
            return
        yield st, w[0], w[1]
        Q, sv = base_nodes[-1]; keep = np.abs(Q - w[0][-1]).max(1) > 0.4; base_nodes[-1] = (Q[keep], sv[keep])      # next: another posture at full depth


def nominal_refusal(geo, r, pos, quat, W, goals, cad, S=Settings, rules=RULE_MM):
    """None if the path keeps every rule incl. the conditions at full depth, else (rule, pair, value, limit, row)."""
    if not r['ok']:
        return (r.get('rule', 'path solve'), r.get('pair'), r.get('value'), r.get('limit'), r.get('row'))
    b = path_rules(geo, r, r['row_posture'], pos, quat, W, goals, S, 1, cad)
    if b is None:
        sv = float(smallest_sv(geo.fk(r['q'][-1:], post_at(r['row_posture'], -1), rigid(quat_R(quat), pos))[2])[0]); w = float(abs(r['q'][-1, 7])); r.update(end_sv=sv, end_waist=w)
        b = ('smallest_sv at full depth', None, sv, END_SV, len(r['q']) - 1) if sv < END_SV else ('waist yaw at full depth', WAIST, w, END_WAIST, len(r['q']) - 1) if w > END_WAIST else None
    if b is None:
        r['checks'] = o = check_rows(geo, r['q'], r['row_posture'], pos, quat, W, cad.part, rules=rules); b = next(((k, v['pair'], v['min_mm'], rules[k], v['row']) for k, v in o.items() if v['breaches']), None)
    if b is None:
        po = post_at(r['row_posture'], -1); p, R, _ = geo.fk(r['q'][-1], po, rigid(quat_R(quat), pos)); set_row(geo, r['q'][-1], po, pos, quat, rigid(R[0], p[0]) @ W); e = r['end_sole_mm'] = float(sole_split(geo)); b = ('load split at full depth', None, e, END_SOLE_MM, len(r['q']) - 1) if not e >= END_SOLE_MM else None
    return b


def _search(geo, q0, posture, pos, quat, W, cad, goals, S=Settings, rules=RULE_MM, grid=LEAN_GRID, shares=(0.3, 0.4, 0.5), advances=(0.012, 0.018, 0.024), pulls=(0.005, 0.02, 0.001, 0.05), verbose=False, *, hold_s):
    """(a) only. For every lean of the grid, smallest first: warm starts (plain ones without lean, then the chains of arm_way());
    the first one whose whole path keeps all rules is kept and shortened with a few ratios correction time : entry time and advances."""
    args = (geo, q0, posture, pos, quat, W, cad.part, cad.slot, goals); log = []

    bad = lambda r: nominal_refusal(geo, r, pos, quat, W, goals, cad, S, rules)

    def attempt(name, lean, **kw):
        r = plan(*args, hold_s=hold_s, lean=lean, **kw); b = bad(r); log.append(dict(start=name, lean=lean, refused=b, end_sv=r.get('end_sv'), end_waist=r.get('end_waist'), detail=r['reason'])); r['refused'] = b
        if verbose:
            print('  lean %.3f %-34s %s' % (lean, name, 'keeps all rules, stop at %.2f s, end %.2f s' % (r['t'][r['stop_row']], r['t'][-1]) if b is None else 'refused: %s %s %s against %s' % (b[0], b[1], b[2] if b[2] is None else round(b[2], 4), b[3])), flush=True)
        return r

    first = last = None
    for lean in grid:
        for pull in pulls if lean == 0 else ():
            r = attempt('pull %.3f' % pull, 0.0, S=type('S1', (S,), dict(pull=pull))); last = last or r
            if r['refused'] is None:
                first = r; break
        if first is None:
            pr = plan(*args, hold_s=hold_s, lean=lean, S=S, probe=True)
            if not pr['ok']:
                last = last or dict(pr, refused=(pr['rule'], pr['pair'], pr['value'], pr['limit'], None)); break
            n = 0
            for st, Qw, cost in arm_way(geo, np.asarray(q0, float), pr, rules):
                n += 1; r = attempt('chain %d (%.2f rad2)' % (n, cost), lean, S=S, way=(st, Qw)); last = last or r
                if r['refused'] is None:
                    first = r; break
            if n == 0:
                log.append(dict(start='chains', lean=lean, refused=('no chain of postures to full depth', None, None, None, None)))
                if verbose:
                    print('  lean %.3f no chain of postures to full depth' % lean, flush=True)
        if first is not None:
            break
    if first is None:
        b = log[-1]['refused'] if last is None else last['refused']; r = last or {}; r.update(ok=False, reason='no warm start keeps all rules', log=log, **dict(zip(('rule', 'pair', 'value', 'limit', 'row'), b))); return r
    best = first; best['settings'] = S; lean = first['lean']
    for adv in advances:
        for share in shares:
            S1 = type('S1', (S,), dict(advance=adv)); w = dict(first, T=np.array([share * first['T'][1], first['T'][1], first['T'][2]])); r = plan(*args, hold_s=hold_s, S=S1, warm=w, lean=lean); r['log'] = log
            if r['ok'] and r['stop_row'] < best['stop_row'] and bad(r) is None:
                best = r; best['settings'] = S1
    best['log'] = log
    return best


# ---- rule check of all rows -------------------------------------------------------------------------------------------
class Bounds:
    """Largest possible motion [mm] of the shapes between neighbouring rows. A rigid body that goes from one pose to the next moves
    each of its points by at most |shift of its centre| + 2 sin(turn / 2) * (largest distance of a point from the centre); so a
    measured distance minus the sum of these steps is a true lower bound for the rows left out."""

    def __init__(self, geo, posture, part_pts):
        m, d = geo.m, geo.d; self.geo = geo; self.c = (part_pts.min(0) + part_pts.max(0)) / 2; self.r = float(np.linalg.norm(part_pts - self.c, axis=1).max())
        key = tuple(float(np.ravel(posture[n])[0]) for n in geo.posture_joints if n != LEAN)           # shapes in the link frames: any row and any lean will do
        if key in geo._balls:
            self.fore, self.rest, self.fixed = geo._balls[key]; return
        d.qpos[:] = m.qpos0
        for n in geo.posture_joints:
            d.qpos[m.joint(n).qposadr[0]] = np.ravel(posture[n])[0]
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
        gs = [g for g in geo.rest if link_of(g) is None]; b = m.body('pelvis').id; X = (d.geom_xpos[gs] - d.xpos[b]) @ d.xmat[b].reshape(3, 3); c = (X.min(0) + X.max(0)) / 2                      # legs: fixed to the pelvis
        self.fore, self.rest, self.fixed = geo._balls[key] = (balls(geo.fore), balls(geo.rest), (c, float((np.linalg.norm(X - c, axis=1) + m.geom_rbound[gs]).max())))

    @staticmethod
    def _step(T, c, r):
        x = T[:, :3, 3] + T[:, :3, :3] @ c
        return 1e3 * (np.linalg.norm(np.diff(x, axis=0), axis=1) + r * np.linalg.norm(np.diff(T[:, :3, :3], axis=0), axis=(1, 2)) / np.sqrt(2))      # |dR| (Frobenius) = 2 sqrt2 sin(turn/2)

    def steps(self, q, posture, base, Wr):
        p, R, _, L = self.geo.fk(q, posture, base, links=True); T = np.tile(np.eye(4), (len(q), 1, 1)); T[:, :3, :3] = R; T[:, :3, 3] = p
        most = lambda balls: np.max([self._step(L[b], *v) for b, v in balls.items()], axis=0)
        return self._step(T @ Wr, self.c, self.r), most(self.fore), most(self.rest)


def _moved(Ta, Tb, c, r):
    """Largest motion [mm] of a ball (centre c, radius r in its frame) from the poses Ta to the poses Tb."""
    return 1e3 * (np.linalg.norm((Tb[:, :3, 3] - Ta[:, :3, 3]) + (Tb[:, :3, :3] - Ta[:, :3, :3]) @ c, axis=1) + r * np.linalg.norm(Tb[:, :3, :3] - Ta[:, :3, :3], axis=(1, 2)) / np.sqrt(2))


def _inv(T):
    X = np.tile(np.eye(4), (len(T), 1, 1)); X[:, :3, :3] = np.swapaxes(T[:, :3, :3], 1, 2); X[:, :3, 3] = -np.einsum('kji,kj->ki', T[:, :3, :3], T[:, :3, 3]); return X


def _pose_rows(geo, q, posture, base, W):
    p, R, _, L = geo.fk(q, posture, base, links=True); T = np.tile(np.eye(4), (len(q), 1, 1)); T[:, :3, :3], T[:, :3, 3] = R, p; return T @ W, L


def _groups(geo):
    """Rule group -> shapes A, shapes B, pairs left out."""
    one = lambda n: [geo.m.geom(n).id]
    return dict(part_wall=(geo.part, geo.walls, None), part_shelf=(geo.part, geo.shelf, None), part_other_rack=(geo.part, geo.other, None), forearm_rack=(geo.fore, geo.rack, None), rest_rack=(geo.rest, geo.rack, None), arm_body=(geo.fore, geo.trunk, None),
                part_body=(geo.part, geo.trunk + geo.shoulder, None), own_links=(*geo.own[:2], geo.own[2]), wrist_links=(*geo.wrist_pairs[:2], geo.wrist_pairs[2]), hand_links=(*geo.in_hand[:2], geo.in_hand[2]),
                **{'part_y+': (geo.part, one('target_cheek0_1'), None), 'part_y-': (geo.part, one('target_divider_D01'), None), 'part_z-': (geo.part, one('target_row1_shelf'), None)})


class Reference:
    """Measured distances of a nominal path every 50 ms, once before the work. bounds(): for the rows of another path of the same course a true
    lower bound of every rule group: distance of the nominal row minus the largest possible motion of the shapes between the two postures, over
    stand, joints, part pose in the hand and the joints that do not belong to the path (fingers, left arm, legs). What the bound clears needs no
    measurement."""

    def __init__(self, geo, r, step=5):
        n = len(r['q']); self.rows = np.unique(np.r_[np.arange(0, n, step), r['stop_row'], r['go_row'], n - 1]); self.marks = (r['stop_row'], r['go_row'], n - 1); self.q = r['q'][self.rows].copy(); self.W = np.array(r['W']); self.base = rigid(quat_R(r['pelvis_quat']), r['pelvis_pos'])
        self.posture = {k: float(np.ravel(v)[0]) for k, v in r['row_posture'].items()}; po = dict(r['row_posture'], **{LEAN: np.broadcast_to(np.asarray(r['row_posture'][LEAN], float), (n,))[self.rows]}); self.T, self.L = _pose_rows(geo, self.q, po, self.base, self.W); G = _groups(geo); self.D = {g: np.zeros(len(self.rows)) for g in G}
        for k in range(len(self.rows)):
            set_row(geo, self.q[k], post_at(po, k), self.base[:3, 3], r['pelvis_quat'], self.T[k])
            for g, x in G.items():
                self.D[g][k] = 1e3 * geo.dist(*x)[0]

    def match(self, n, stop, go, leg):
        """Nominal row for every row of a path with n rows: the same share of the same leg."""
        a, b, c = self.marks; i = np.arange(n, dtype=float); x = b + (c - b) * i / max(n - 1, 1) if leg == 2 else np.where(i <= stop, a * i / max(stop, 1), np.where(i <= go, a, b + (c - b) * (i - go) / max(n - 1 - go, 1)))
        k = np.searchsorted(self.rows, x); k = np.clip(k, 1, len(self.rows) - 1); return np.where(x - self.rows[k - 1] <= self.rows[k] - x, k - 1, k)

    def bounds(self, geo, q, posture, base, W, part_pts, k):
        """Rule group -> lower bound [mm] for every row; k: match()."""
        B = Bounds(geo, posture, part_pts); T, L = _pose_rows(geo, q, posture, base, W); T0, L0 = self.T[k], {b: x[k] for b, x in self.L.items()}; ef, eo = self._other_joints(geo, posture); one = lambda X: np.repeat(X[None], len(q), 0); Bi, B0i = np.linalg.inv(base), np.linalg.inv(self.base)
        most = lambda balls, f0, f1: np.max([_moved(f0(L0[b]), f1(L[b]), *v) for b, v in balls.items()], axis=0); same = lambda X: X; f0, f1 = (lambda X: B0i @ X), (lambda X: Bi @ X)      # rack frame; pelvis frame
        pw = _moved(T0, T, B.c, B.r); fw = most(B.fore, same, same) + ef; ow = np.maximum(most(B.rest, same, same), _moved(one(self.base), one(base), *B.fixed)) + eo; pp, fp, op = _moved(f0(T0), f1(T), B.c, B.r), most(B.fore, f0, f1) + ef, most(B.rest, f0, f1) + eo
        body = {geo.m.body(b).name: b for b in B.fore}; rel = lambda a, b: _moved(_inv(L0[body[a]]) @ L0[body[b]], _inv(L[body[a]]) @ L[body[b]], *B.fore[body[b]]) + 2 * ef; hand = _moved(self.W[None], np.asarray(W, float)[None], B.c, B.r)[0] + 2 * ef
        m = dict(part_wall=pw, part_shelf=pw, part_other_rack=pw, forearm_rack=fw, rest_rack=ow, arm_body=fp + op, part_body=pp + op, own_links=np.maximum(np.maximum(pp, fp), op) + np.maximum(fp, op), wrist_links=np.maximum(rel('right_wrist_roll_link', 'right_wrist_yaw_link'), rel('right_elbow_link', 'right_wrist_pitch_link')), hand_links=np.full(len(q), hand)); m.update({'part_y+': pw, 'part_y-': pw, 'part_z-': pw})
        return {g: self.D[g][k] - x - 1e-6 for g, x in m.items()}

    def _other_joints(self, geo, posture):
        """Largest motion [mm] of forearm and hand shapes and of the other shapes against their links, because joints outside the path differ."""
        other = [n for n in geo.posture_joints if n not in (LEAN, PITCH)]; new = {n: float(np.ravel(posture[n])[0]) for n in other}      # waist roll and pitch move links: that is in the link poses
        if all(new[n] == self.posture[n] for n in other):
            return 0.0, 0.0
        m, d = geo.m, geo.d; x = []
        for v in (self.posture, new):
            d.qpos[:] = m.qpos0
            for n in other:
                d.qpos[m.joint(n).qposadr[0]] = v[n]
            mujoco.mj_kinematics(m, d); x.append((d.geom_xpos.copy(), d.geom_xmat.copy()))
        s = 1e3 * (np.linalg.norm(x[1][0] - x[0][0], axis=1) + m.geom_rbound * np.linalg.norm(x[1][1] - x[0][1], axis=1) / np.sqrt(2)); return float(s[geo.fore].max()), float(s[geo.rest].max())


def set_row(geo, q8, posture, pelvis_pos, pelvis_quat, T_part):
    """Place robot and part for exact distances."""
    m, d = geo.m, geo.d; d.qpos[:] = m.qpos0; d.qpos[:3] = pelvis_pos; d.qpos[3:7] = pelvis_quat
    for n in geo.posture_joints:
        d.qpos[m.joint(n).qposadr[0]] = posture[n]
    d.qpos[geo.adr] = q8; geo.place_part(T_part[:3, 3], Rot.from_matrix(T_part[:3, :3]).as_quat()[[3, 0, 1, 2]])
    mujoco.mj_kinematics(m, d)


def check_rows(geo, q, posture, pelvis_pos, pelvis_quat, W, part_pts, every=False, groups=None, slack=1.0, rules=RULE_MM, W_rows=None, low=None):
    """Signed distances against the rules for all rows. every=False: after a distance D the next rows are left out as long as D minus
    the largest possible motion since then stays above rule + slack, so every row is either measured or bounded.
    W_rows: optional part pose in the wrist frame per row (N,4,4), for a part that drifts in the hand. low: lower bounds per row from
    Reference.bounds(); rows that they clear are not measured (min_mm is inf and pair None if a whole rule is cleared).
    Returns per rule: min_mm (smallest of the MEASURED rows, not the minimum of all rows unless every=True), pair, row, breaches, measured, bound_mm (true lower bound over all rows)."""
    m, d = geo.m, geo.d; base = rigid(quat_R(pelvis_quat), pelvis_pos); Wr = np.repeat(np.asarray(W, float)[None], len(q), 0) if W_rows is None else np.asarray(W_rows, float)
    bp, bf, bo = Bounds(geo, posture, part_pts).steps(q, posture, base, Wr)
    if not np.isfinite([bp, bf, bo]).all():                          # a bound that is not a number would leave rows out silently
        raise PathRefusal('missing input', 'rows', detail='joint angles, posture or part pose not finite')
    p, R, _ = geo.fk(q, posture, base); quat = Rot.from_matrix(R @ Wr[:, :3, :3]).as_quat()[:, [3, 0, 1, 2]]; tp = p + np.einsum('kij,kj->ki', R, Wr[:, :3, 3])
    d.qpos[:] = m.qpos0; d.qpos[:3] = pelvis_pos; d.qpos[3:7] = pelvis_quat
    for n in geo.posture_joints:
        d.qpos[m.joint(n).qposadr[0]] = np.ravel(posture[n])[0]
    lean = np.broadcast_to(np.asarray(posture[LEAN], float), (len(q),)); G = dict(part_wall=(geo.part, geo.walls, bp), part_shelf=(geo.part, geo.shelf, bp), part_other_rack=(geo.part, geo.other, bp), forearm_rack=(geo.fore, geo.rack, bf),
             rest_rack=(geo.rest, geo.rack, bo), arm_body=(geo.fore, geo.trunk, bf + bo), part_body=(geo.part, geo.trunk + geo.shoulder, bp + bo),
             own_links=(*geo.own[:2], np.maximum(np.maximum(bp, bf), bo) + np.maximum(bf, bo)), wrist_links=(*geo.wrist_pairs[:2], 2 * bf),
             hand_links=(*geo.in_hand[:2], 0 * bf if W_rows is None else bp + bf))                     # rigid while part and fingers stay as they are
    skip = dict(own_links=geo.own[2], wrist_links=geo.wrist_pairs[2], hand_links=geo.in_hand[2])
    G = {k: (A, B, np.r_[0, np.cumsum(b)]) for k, (A, B, b) in G.items() if groups is None or k in groups}
    nxt = {k: 0 for k in G}; out = {k: dict(min_mm=np.inf, pair=None, row=None, breaches=0, measured=0, bound_mm=np.inf) for k in G}
    if low is None:
        must = {k: None for k in G}
    else:                                                            # rows that the bounds against the nominal path do not clear, and the next one of them after each row
        must = {}
        for k in G:
            i = np.flatnonzero(low[k] <= rules[k] + 0.01); must[k] = i; out[k]['bound_mm'] = float(np.delete(low[k], i).min()) if len(i) < len(q) else np.inf; nxt[k] = int(i[0]) if len(i) else len(q)
    for r in range(len(q)) if low is None else sorted(set(np.concatenate([must[k] for k in G]).astype(int).tolist())) if G else ():
        due = [k for k in G if nxt[k] <= r and (low is None or low[k][r] <= rules[k] + 0.01)]
        if not due:
            continue
        d.qpos[geo.adr] = q[r]; d.qpos[geo.lean_adr] = lean[r]; geo.place_part(tp[r], quat[r]); mujoco.mj_kinematics(m, d)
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
        self.kept = {}; self.part = geo.part_points(); self.hull = self.part[ConvexHull(self.part, qhull_options='QJ').vertices]; self.slot = geo.slot_plates(); self.part_thin = thin_points(self.part, np.array([1.0, 0, 0]))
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
    lr = np.asarray(r['lean_rows']); lr = np.r_[lr[:1], lr[:1], lr, lr[-1:], lr[-1:]]; v = np.abs(np.diff(lr)) / ROW_S; a = np.abs(np.diff(lr, 2)) / ROW_S ** 2
    if v.max() > LEAN_V + 1e-6 or a.max() > A_LIM or abs(lr[-1]) > LEAN_MAX + 0.01:
        return 'lean speed, acceleration or size', LEAN, float(v.max()), LEAN_V, int(v.argmax())
    if r['sv_min'] < SV_MIN:
        return 'smallest_sv', None, r['sv_min'], SV_MIN, int(smallest_sv(J).argmin())
    # part on its line, by depth and not by time: leg 1 on goal 1 once the front is past x = -0.010 m; leg 2 on the way from its start pose to goal 2, then on goal 2
    n = np.arange(len(q)); two = n >= r['go_row'] if leg == 1 else n >= 0; Wi = np.linalg.inv(W); err = np.zeros(len(q))
    if leg == 1:
        on = (front > -0.010) & ~two; g = goals[1]; tw = np.stack([tp[:, 0], np.full(len(q), g['y']), np.full(len(q), g['z'])], 1) + g['R'] @ Wi[:3, 3]; err = np.where(on, 1e3 * np.linalg.norm(p - tw, axis=1), 0)
    k0 = r['go_row']; L2 = Line(rigid(Rp[k0], tp[k0]), goals[2], cad.part); x = np.linspace(0, 1, 4001); trav = tp[two, 0] - tp[k0, 0]; y = np.interp(trav / max(trav[-1], 1e-9), ramp01(x), x); Rl, pl = L2.pose(ramp01(y / S.corr2), trav); err[two] = 1e3 * np.linalg.norm(p[two] - (pl + Rl @ Wi[:3, 3]), axis=1)
    r['wrist_err_mm'] = float(err.max())
    if err.max() > 0.5:
        return 'wrist target in the slot', None, float(err.max()), 0.5, int(err.argmax())
    return None


def _nominal(geo, q_start, posture, pelvis_pos, pelvis_quat, W, cad=None, S=Settings, verbose=False, goals=None, rules=RULE_MM, grid=LEAN_GRID, entry=None, *, latency, hold_s, still_s):
    """(a) before the image, once per stand of the library: goals by the rule, lean, path, row check. Returns the path dict for correct().
    entry: library entry as warm start, its lean is kept; no search, a path that breaks a rule is refused."""
    c0 = time.perf_counter()
    q_start = np.asarray(q_start, float); posture = dict(posture)
    if len(q_start) == 9:
        posture[LEAN] = float(q_start[8]); q_start = q_start[:8]
    cad = cad or Cad(geo, posture, W); W = np.asarray(W, float); p, R, _ = geo.fk(q_start, posture, rigid(quat_R(pelvis_quat), pelvis_pos)); T = rigid(R[0], p[0]) @ W; goals = goals or choose_goals(T, W, cad, latency, 1, hold_s=hold_s, still_s=still_s)
    if entry is None:
        r = _search(geo, q_start, posture, pelvis_pos, pelvis_quat, W, cad, goals, S=S, rules=rules, grid=grid, verbose=verbose, hold_s=hold_s)
    else:
        r = plan(geo, q_start, posture, pelvis_pos, pelvis_quat, W, cad.part, cad.slot, goals, hold_s=hold_s, S=S, lean=entry['lean'], warm=entry['stage2']); r['settings'] = S; b = nominal_refusal(geo, r, pelvis_pos, pelvis_quat, W, goals, cad, S, rules)
        if b is not None:
            r.update(ok=False, reason=r.get('reason') or 'library entry moved to this stand', **dict(zip(('rule', 'pair', 'value', 'limit', 'row'), b)))
    r.update(pelvis_pos=np.array(pelvis_pos, float), pelvis_quat=np.array(pelvis_quat, float), posture=posture, goals=goals, W=W, cad=cad, leg=1, rules=rules, z_ref=float(T[2, 3]), compute_s=time.perf_counter() - c0)
    if r['ok']:
        r['x0_row'] = int(np.argmax(r['front'] >= 0.0))
    return r


def _correct(geo, path, base_shift, W_measured, t_image, leg=1, q_now=None, posture=None, goals=None, *, latency, hold_s, still_s):
    """(b) after an image: corrected path for the measured stand and the measured part pose in the hand; no search over arm postures, the lean of
    the nominal path is kept.
      path        result of nominal() for the nearest stand, for both legs
      base_shift  measured pelvis pose relative to the pose of the path: (dx, dy, dz, droll, dpitch, dyaw) [m, rad], see base_shift_of()
      W_measured  4x4 part pose in the wrist frame;  t_image  time stamp of the image;  latency  time from the image to row 0. All times and drift budgets count from the image to the rows, not from the compute time
      q_now       commanded joints at rest, 8 values in the order JOINTS or 9 with waist_roll_joint; needed for leg 2, leg 1 default: row 0 of the path
      posture     encoder values of all other joints; default: the posture of the path
    The goals are chosen again by the same rule, because the gap of the hand depends on how the part sits in it.
    Returns ok and t, q (10 ms rows), lean_rows, stop_row, go_row, goals, times from the image, free margins above the rules at front x = 0 and at
    the stop (leg 2: at its start and at full depth) and the drift budget there; or ok=False with rule, pair, value, limit, row."""
    c0 = time.perf_counter(); no = dict(ok=False, value=None, limit=None, row=None, compute_s=0.0)
    S, cad = path['settings'], path['cad']; b = np.asarray(base_shift, float);
    pos = path['pelvis_pos'] + b[:3]; Rb = Rot.from_euler('zyx', [b[5], b[4], b[3]]).as_matrix() @ quat_R(path['pelvis_quat']); quat = Rot.from_matrix(Rb).as_quat()[[3, 0, 1, 2]]; posture = dict(posture or path['posture']); W = np.array(W_measured, float)
    q0 = np.asarray(path['q'][0] if q_now is None else q_now, float); legs = (1, 2) if leg == 1 else (2,); lean = path['lean'] if leg == 1 else 0.0
    if len(q0) == 9:
        posture[LEAN] = float(q0[8]); q0 = q0[:8]
    if leg == 2 and abs(posture[LEAN] - path['lean_rows'][-1]) > 0.005:       # the lean of the nominal path must be there at the stop
        return dict(no, rule='missing input', pair='lean at the stop', value=float(posture[LEAN]), limit=float(path['lean_rows'][-1]))

    def refuse(rule, pair=None, value=None, limit=None, row=None, **kw):
        return dict(ok=False, rule=rule, pair=pair, value=value, limit=limit, row=row, compute_s=time.perf_counter() - c0, pelvis_pos=pos, pelvis_quat=quat, W=W, **kw)
    p, R, _ = geo.fk(q0, posture, rigid(Rb, pos)); T = rigid(R[0], p[0]) @ W; lat = latency
    if goals is None:
        goals = choose_goals(T, W, cad, lat, leg, hold_s, still_s, path['x0_row'] * ROW_S, path['stop_row'] * ROW_S, (len(path['knots'][2]) - 1) * KNOT_S, z_ref=path['z_ref'])
    c1 = time.perf_counter(); r = plan(geo, q0, posture, pos, quat, W, cad.part, cad.slot, goals, legs=legs, warm=path, hold_s=hold_s, S=S, lean=lean); c2 = time.perf_counter()
    if not r['ok']:                                                            # name the rule that the unsettled path breaks, if there is one
        bad = path_rules(geo, r, r['row_posture'], pos, quat, W, goals, S, leg, cad) if 'q' in r else None
        return refuse(*(bad or (r.get('rule', 'path solve'), r.get('pair'), r.get('value'), r.get('limit'))), detail=r['reason'], goals=goals)
    r.update(pelvis_pos=pos, pelvis_quat=quat, posture=posture, goals=goals, settings=S, W=W, cad=cad, leg=leg, rules=path['rules'], z_ref=path['z_ref'] if leg == 2 else float(T[2, 3])); bad = path_rules(geo, r, r['row_posture'], pos, quat, W, goals, S, leg, cad)
    if bad:
        return refuse(*bad, goals=goals)
    ref = path.get('ref'); low = None
    if ref is not None:
        low = ref.bounds(geo, r['q'], r['row_posture'], rigid(Rb, pos), W, cad.part, ref.match(len(r['q']), r['stop_row'], r['go_row'], leg)); r['low'] = low
    o = check_rows(geo, r['q'], r['row_posture'], pos, quat, W, cad.part, rules=path['rules'], low=low)
    for k, x in o.items():
        if x['breaches']:
            return refuse(k, x['pair'], x['min_mm'], path['rules'][k], x['row'], goals=goals)
    i0 = int(np.argmax(r['front'] >= 0.0)) if leg == 1 else 0; i1 = r['stop_row'] if leg == 1 else len(r['q']) - 1; free = [side_margins(geo, r['q'][i], post_at(r['row_posture'], i), pos, quat, W) for i in (i0, i1)]
    comp = time.perf_counter() - c0; ts = latency; tm = [ts + i * ROW_S for i in (i0, i1)]; names = ('x0', 'stop') if leg == 1 else ('stop', 'end')
    r.update(checks=o, x0_row=i0, compute_s=comp, choice_s=c1 - c0, solve_s=c2 - c1, check_s=c0 + comp - c2, t_start_from_image=ts)
    for n, a, f in zip(names, tm, free):
        r['t_%s_from_image' % n] = a; r['free_' + n] = f; r['budget_%s_mm' % n] = DRIFT * a + MEAS_ERR
    if leg == 1:
        r['budget_stop_end_mm'] = DRIFT * (tm[1] + hold_s) + MEAS_ERR
    return r


# ---- third goal: release pose, after full depth --------------------------------------------------------------------------
def lowering_walls(hull, TP, plates, t0_s, lower_s):
    """Launch rule for both side walls during the lowering, each pose with its own time: gap to the plane of the wall - 3 mm >= 2.0 mm/s x time since the image
    + 2 mm. TP: part poses at equal times from t0_s (start, seconds since the image) over lower_s. Returns None or the largest shortage: wall, gap, needed gap, row."""
    y = np.einsum('kj,nj->kn', TP[:, 1, :3], hull) + TP[:, 1, 3][:, None]; need = PART_MM + MEAS_ERR + DRIFT * (t0_s + np.linspace(0, lower_s, len(TP))); low, high = WALLS
    gaps = np.stack([1e3 * (y.min(1) - plates[low][1][1]), 1e3 * (plates[high][0][1] - y.max(1))]); w, k = np.unravel_index((gaps - need).argmin(), gaps.shape); return None if gaps[w, k] >= need[k] - 1e-6 else (WALLS[w], float(gaps[w, k]), float(need[k]), int(k))


def release(geo, r, t_shelf_s, T_part=None, lower_s=LOWER_S, lowering=True, **limits):
    """Release pose after a path r that ends at full depth, and the lowering to it: the pose with the largest worst case of the free width among
    those that keep the drift rule at the wall (gap >= 3 mm + 2 mm + 2.0 mm/s x time from the image to the shelf), see slot_release.
    t_shelf_s: time from the last image to the shelf. T_part: part pose at full depth from a newer measurement; default: from the path and its W.
    The measured roll and pitch of the part are kept, only yaw and side change while the part goes down until its lowest point is at shelf height.
    lowering: the way down is planned to show that the arm can reach the pose under all rules (part_shelf excepted); contact, creep and overtravel are
    not part of it. False (inside the time slot of correct()): only the posture at the end is found and checked. Returns dict ok, goal (pose T, yaw, side, roll, expected_mm, worst_mm, worst_at, wall_gap_mm, gap_need_mm), q, lean, or the refusal."""
    part, slot = PART_BODY, SLOT; pos, quat, W = r['pelvis_pos'], r['pelvis_quat'], r['W']; base = rigid(quat_R(quat), pos); po = post_at(r['row_posture'], -1); q0 = np.asarray(r['q'][-1], float)
    p, R, _ = geo.fk(q0, po, base); T0 = rigid(R[0], p[0]) @ W if T_part is None else np.asarray(T_part, float); W = np.linalg.inv(rigid(R[0], p[0])) @ T0; pts = r['cad'].part; plates = r['cad'].slot; no = lambda rule, pair=None, value=None, limit=None, row=None, detail='', **k: dict(k, ok=False, rule=rule, pair=pair, value=value, limit=limit, row=row, detail=detail)
    try:
        yaw0, side0, roll0 = SR.pose_of(part, slot, T0, R_LEVEL); wall = SR.table(part, slot)['wall']
    except SR.NoSettlingData as e:
        return no('free width', (part, slot), detail='no settling data: %s' % e)

    def pose(yaw, side):
        T = np.eye(4); T[:3, :3] = Rot.from_rotvec([0, 0, np.radians(yaw - yaw0)]).as_matrix() @ T0[:3, :3]; T[0, 3] = T0[0, 3]; T[1, 3] = SR.origin_y(part, slot, side); T[2, 3] = plates['target_row1_shelf'][1][2] - (pts @ T[2, :3]).min(); return T
    gap = lambda yaw, side: 1e3 * ((pts @ (T := pose(yaw, side))[1, :3]).min() + T[1, 3] - plates[wall][1][1])
    need = PART_MM + MEAS_ERR + DRIFT * float(t_shelf_s); g = SR.choose(part, slot, roll0, gap, need, **limits); g.update(from_yaw_deg=yaw0, from_side_mm=side0, t_shelf_s=float(t_shelf_s))
    if g['rule'] is not None:
        v, lim, text = g['refusal']; return no(g['rule'], (part, wall), v, lim, detail=text, goal=g)
    T1 = pose(g['yaw_deg'], g['side_mm']); g['T'] = T1; n = _ceil_knots(lower_s); u = ramp01(np.linspace(0, 1, n + 1)); w = Rot.from_matrix(T1[:3, :3] @ T0[:3, :3].T).as_rotvec(); Wi = np.linalg.inv(W)
    TP = np.tile(np.eye(4), (n + 1, 1, 1)); TP[:, :3, :3] = Rot.from_rotvec(u[:, None] * w).as_matrix() @ T0[:3, :3]; TP[:, :3, 3] = T0[:3, 3] + u[:, None] * (T1[:3, 3] - T0[:3, 3]); bad = lowering_walls(r['cad'].hull, TP, plates, float(t_shelf_s) - lower_s, lower_s)
    if bad:
        return no('wall gap during the lowering', (part, bad[0]), *bad[1:], goal=g)
    TP = TP @ Wi; q = q0; Q = [q0]
    if not lowering:
        q, e, _ = ik(geo, q0, po, base, TP[-1, :3, 3], TP[-1, :3, :3], geo.lo, geo.hi); q = q[None]; sv = float(smallest_sv(geo.fk(q, po, base)[2])[0]); rules = dict(r.get('rules') or RULE_MM, part_shelf=-0.5); out = dict(goal=g, q_end=q[0], lean=float(po[LEAN]), sv_min=sv, detail='posture at the release')
        if 1e3 * e > 0.5 or sv < SV_MIN:
            return no(*(('wrist target in the slot', None, 1e3 * e, 0.5) if 1e3 * e > 0.5 else ('smallest_sv', None, sv, SV_MIN)), **out)
        o = out['checks'] = check_rows(geo, q, po, pos, quat, W, pts, rules=rules); bad = next(((k, x['pair'], x['min_mm'], rules[k], x['row']) for k, x in o.items() if x['breaches']), None)
        return no(*bad, **out) if bad else dict(out, ok=True, rule=None)
    for k in range(1, n + 1):
        q = ik(geo, q, po, base, TP[k, :3, 3], TP[k, :3, :3], geo.lo, geo.hi, iters=30, toward=q0)[0]; Q.append(q)
    Q, step = solve_knots(geo, q0, po, base, TP[:, :3, 3], TP[:, :3, :3], np.zeros(n + 1, bool), [0, n], Settings, np.array(Q), np.array(Q)); t, q, v, a = rows_of(Q, 0, n); q[0] = q0; p, R, J = geo.fk(q, po, base); sv = smallest_sv(J)
    out = dict(goal=g, t=t, q=q, lean=float(po[LEAN]), sv_min=float(sv.min()), v_max=float(np.abs(v).max()), a_max=float(np.abs(a).max())); mar = np.minimum(q - geo.lo, geo.hi - q); i, j = np.unravel_index(mar.argmin(), mar.shape); err = 1e3 * max(np.linalg.norm(p[-1] - TP[-1, :3, 3]), np.linalg.norm(p[::5] - TP[:, :3, 3], axis=1).max())
    for bad, x in ((not np.isfinite(Q).all() or step > 0.005, ('path solve', None, step, 0.005)), (mar[i, j] < -1e-9, ('joint margin', JOINTS[j], float(q[i, j]), float(geo.lo[j] if q[i, j] < geo.lo[j] else geo.hi[j]), int(i))),
                   (out['v_max'] > V_LIM, ('joint speed', None, out['v_max'], V_LIM)), (out['a_max'] > A_LIM, ('joint acceleration', None, out['a_max'], A_LIM)), (sv.min() < SV_MIN, ('smallest_sv', None, float(sv.min()), SV_MIN, int(sv.argmin()))), (err > 0.5, ('wrist target in the slot', None, float(err), 0.5))):
        if bad:
            return no(*x, **dict(out, detail='lowering to the release pose'))
    rules = dict(r.get('rules') or RULE_MM, part_shelf=-0.5); o = out['checks'] = check_rows(geo, q, po, pos, quat, W, pts, rules=rules)
    for k, x in o.items():
        if x['breaches']:
            return no(k, x['pair'], x['min_mm'], rules[k], x['row'], **dict(out, detail='lowering to the release pose'))
    return dict(out, ok=True, rule=None)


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
    """The named grasp links may touch the part, not stand deep inside it (wrong W or fingers). The pairs inside the hand (hand_links) do not depend on the
    arm: a wrong grip is refused here, before any search."""
    q = 0.5 * (geo.lo + geo.hi); base = np.eye(4); p, R, _ = geo.fk(q, posture, base); set_row(geo, q, posture, base[:3, 3], np.array([1.0, 0, 0, 0]), rigid(R[0], p[0]) @ np.asarray(W, float))
    v, pr = geo.dist(geo.part, [g for g in geo.hand if geo.m.body(geo.m.geom_bodyid[g]).name in geo.grasp_links])
    if not 1e3 * v >= -GRASP_DEPTH_MM:
        raise PathRefusal('grasp_contact', (geo.gname(pr[0]), geo.gname(pr[1])), 1e3 * v, -GRASP_DEPTH_MM)
    v, pr = geo.dist(*geo.in_hand)
    if not 1e3 * v >= RULE_MM['hand_links']:
        raise PathRefusal('hand_links', (geo.gname(pr[0]), geo.gname(pr[1])), 1e3 * v, RULE_MM['hand_links'])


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


def raw_distances(geo, r, rows, low=None):
    """Smallest signed distances [mm] of a path at the given rows, exact shapes, nothing subtracted. A row is left out where the largest possible
    motion since a measured one, or low (Reference.bounds() for all rows of the path), shows that it cannot go below the smallest value so far."""
    rows = np.asarray(rows); q = r['q'][rows]; po = dict(r['posture'], **{LEAN: r['lean_rows'][rows]}); base = rigid(quat_R(r['pelvis_quat']), r['pelvis_pos']); p, R, _ = geo.fk(q, po, base)
    bp, bf, _ = Bounds(geo, po, r['cad'].part).steps(q, po, base, np.repeat(r['W'][None], len(q), 0)); cp, cf = (np.r_[0, np.cumsum(b)] for b in (bp, bf)); S = _groups(geo); out = {}; X = np.einsum('kij,nj->kni', R @ r['W'][:3, :3], r['cad'].hull) + (p + R @ r['W'][:3, 3])[:, None]; sl = r['cad'].slot
    plane = {'part_y+': 1e3 * (sl['target_cheek0_1'][0][1] - X[:, :, 1].max(1)), 'part_y-': 1e3 * (X[:, :, 1].min(1) - sl['target_divider_D01'][1][1]), 'part_z-': 1e3 * (X[:, :, 2].min(1) - sl['target_row1_shelf'][1][2])}
    for n, g, c in (('part_y+', 'part_y+', cp), ('part_y-', 'part_y-', cp), ('part_z-', 'part_z-', cp), ('hand', 'forearm_rack', cf)):
        lb = np.full(len(q), -np.inf) if low is None else low[g][rows].copy(); best = np.inf; k = len(q) - 1
        if n in plane:                                                         # the part cannot be nearer to a plate than its outermost point to the plane of the plate
            lb = np.maximum(lb, plane[n] - 2e-3); k = int(lb.argmin())
        while True:                                                            # from the last row, where the distances are smallest; then always the row with the lowest bound
            set_row(geo, q[k], post_at(po, k), r['pelvis_pos'], r['pelvis_quat'], rigid(R[k], p[k]) @ r['W']); v = 1e3 * float(geo.dist(*S[g])[0]); best = min(best, v); lb = np.maximum(lb, v - np.abs(c - c[k]) - 1e-9); lb[k] = np.inf; k = int(lb.argmin())
            if lb[k] >= best:
                break
        out[n] = best
    return out


def command(r):
    """Joint commands of a path: rows x 9, order COMMAND."""
    return np.column_stack([r['q'], r['lean_rows']])


def plan_nominal(geo, q_start, posture, pelvis_pos, pelvis_quat, W, row0_s, slot_s, picture_s, still_s, verbose=False, goals=None, grid=LEAN_GRID, release_rule={}, entry=None):
    """Nominal path for this stand, before the image. Returns dict(path, planning_ticks, wall_ms); path is the input of correct().
    entry: library entry of a stand nearby, slot_library.load(): it is moved to this stand without a search (for the robot, some seconds); a path that
    then breaks a rule is refused by name. Without entry the path is searched (generator, tests): longer than the slot PLAN_TICKS on many stands.
    row0_s: time from the image to row 0 that the flow reserves (measurement and correction) [s], the goals are chosen for it; slot_s: share of it
    that the flow reserves for correct() [s]; picture_s: time from the 0.20 m stop to the second image [s]: the stop lasts picture_s + row0_s, and leg 1 is counted to its end; still_s: planned standstill at full depth [s], after it the lowering starts or the run ends; release_rule: see correct(). path['release']: release() for the nominal path."""
    if not isinstance(geo, Geometry):
        raise PathRefusal('missing input', 'geo', detail='Geometry(model, grasp_links) expected')
    _need(q_start=(q_start, ((9,),)), pelvis_pos=(pelvis_pos, ((3,),)), pelvis_quat=(pelvis_quat, ((4,),)), W=(W, ((4, 4),))); _slot(row0_s, slot_s); _waits(picture_s, still_s)
    if np.abs(pelvis_pos).max() > 100:
        raise PathRefusal('missing input', 'pelvis_pos', detail='more than 100 m from the rack')
    _inputs(geo, posture, W, 'W', pelvis_quat, 'pelvis_quat'); posture = {k: float(posture[k]) for k in geo.posture_joints}; _grasp(geo, posture, W)
    entry = _entry(entry); c0 = time.perf_counter(); r = _nominal(geo, np.array(q_start, float), posture, np.array(pelvis_pos, float), np.array(pelvis_quat, float), np.array(W, float), latency=float(row0_s), verbose=verbose, goals=goals, grid=grid, entry=entry, hold_s=float(picture_s + row0_s), still_s=float(still_s))
    if not r['ok']:
        _raise(r)
    r.update(geo=geo, nominal=True, row0_s=float(row0_s), slot_s=float(slot_s), picture_s=float(picture_s), still_s=float(still_s), ref=Reference(geo, r)); r['release'] = _released(geo, r, row0_s + (len(r['q']) - 1 - r['go_row']) * ROW_S, float(still_s), release_rule)
    return dict(path=r, command=command(r), planning_ticks=PLAN_TICKS, wall_ms=1e3 * (time.perf_counter() - c0))


def _entry(entry):
    """Own copy of the parts of a library entry that a warm start needs, or None."""
    if entry is None:
        return None
    try:
        s = entry['stage2']; e = dict(lean=entry['lean'], T=s['T'], **{'%s %d' % (k, l): s[k][l] for k in ('knots', 'tau') for l in (1, 2)})
    except (KeyError, TypeError, IndexError):
        raise PathRefusal('missing input', 'entry', detail='result of slot_library.load() expected') from None
    size = lambda x, *more: (tuple([max(np.shape(x)[0], 3)] + list(more)) if np.ndim(x) else (3, *more),)
    _need(**{'entry lean': (e['lean'], ((),)), 'entry T': (e['T'], ((3,),)), **{'entry ' + k: (v, size(v, 8) if k[0] == 'k' else size(v)) for k, v in e.items() if k not in ('lean', 'T')}})
    for l in (1, 2):
        if len(e['tau %d' % l]) != len(FINE):
            raise PathRefusal('missing input', 'entry tau %d' % l, value=len(e['tau %d' % l]), limit=len(FINE), detail='number of time values')
    if not 0 <= e['lean'] <= max(LEAN_GRID) + 1e-9:
        raise PathRefusal('missing input', 'entry lean', value=float(e['lean']), limit=float(max(LEAN_GRID)))
    return dict(lean=float(e['lean']), stage2=dict(T=np.array(e['T'], float), **{k: {l: np.array(e['%s %d' % (k, l)], float) for l in (1, 2)} for k in ('knots', 'tau')}))


def _slot(row0_s, slot_s):
    _need(row0_s=(row0_s, ((),)), slot_s=(slot_s, ((),)))
    if not 0 < slot_s <= row0_s + 1e-9:
        raise PathRefusal('missing input', 'slot_s', value=float(slot_s), limit=float(row0_s), detail='the slot of correct() lies between the image and row 0')


def _waits(picture_s, still_s):
    _need(picture_s=(picture_s, ((),)), still_s=(still_s, ((),)))
    for n, v in (('picture_s', picture_s), ('still_s', still_s)):
        if v < 0:
            raise PathRefusal('missing input', n, detail='negative')


def _released(geo, r, t_full_s, still_s, rule, lowering=True):
    """release() for the end of a path. t_full_s: time from the image to full depth, still_s later the lowering starts: exactly where the launch rule of leg 2 ends. rule None: no release planned for this path."""
    if rule is None:
        return None
    if not isinstance(rule, dict) or not set(rule) <= {'lower_s', 'box', 'pose_min', 'box_min', 'yaws', 'sides'}:
        raise PathRefusal('missing input', 'release_rule', detail='dict with lower_s, box, pose_min, box_min, yaws, sides expected; the wait before the lowering is still_s')
    o = release(geo, r, t_full_s + still_s + rule.get('lower_s', LOWER_S), lowering=lowering, **rule)
    if not o['ok']:
        _raise(o)
    return o


def correct(path, base_shift, W_measured, t_image, leg=1, q_now=None, posture=None, still_s=None, t_start=None, row0_s=None, slot_s=None, picture_s=None, release_rule={}):
    """Corrected path for the measured stand and the measured part pose in the hand. still_s: planned standstill at full depth after leg 2 [s], default: the
    value of the nominal path; the lowering starts at its end, the CALLER refuses a later start (the stop after leg 1 lasts picture_s + row0_s: to the first row of leg 2). picture_s: time from the stop to the second image that leg 1 is counted with, default: the value of
    the nominal path; before leg 1 the real time is not known, so the longest one that the flow allows belongs here. row0_s: time from the image to row 0 that the flow reserves, default: the value of the nominal path; a shorter one only
    adds margin. slot_s: share of row0_s for this call, default: the value of the nominal path. t_start: time of row 0 on the clock of t_image, default t_image + row0_s, never earlier; a later start (retry) has to be given, because all times below count from the image. path: always the result of plan_nominal(), for leg 2 too. Returns
      command          rows x 9 joint angles, order COMMAND, 10 ms, row 0 at t_start
      path             dict with t (0 = first row, 10 ms), q (rows x 8, order JOINTS), lean_rows, stop_row, go_row, goals, pelvis_pos, pelvis_quat, W
      planning_ticks   the slot slot_s in ms; wall_ms: measured time of this whole call, for the log only
      t_to_x0_s        time from t_image to the part front at x = 0 (leg 2: None, the front is already inside)
      t_to_stop_s      time from t_image to the 0.20 m stop (leg 2: to full depth)
      t_to_stop_end_s  time from t_image to the end of the standstill of still_s after it (leg 1: the 0.20 m stop, to the start of leg 2; leg 2: the standstill at full
                       depth, to the start of the lowering): the time for the launch rule
      margins_mm       raw smallest signed distances over the rows of the called leg (leg 1: row 0 to the end of the stop), measured every
                       50 ms and at the last row: part_y+ to target_cheek0_1, part_y- to target_divider_D01, part_z- to target_row1_shelf,
                       hand: forearm, wrist, palm and fingers to all bodies of both racks
      picture_max_s    leg 1: longest time from the 0.20 m stop to the second image with which the part still keeps the launch rule to the start of leg 2
                       (row0_s counted again for the second image). The caller refuses leg 2 when the real time is longer. None for leg 2
      release          leg 2: result of release(), the third goal: goal (yaw, side, roll, expected and worst free width, wall gap, pose T of the part)
                       and the posture q_end there; the way down is planned with release() after the slot; refusal 'free width' or 'wall gap at the release'. None for leg 1. release_rule: other values
                       for lower_s, box, pose_min, box_min, yaws, sides; None = the path is not followed by a release
    or raises PathRefusal. The CALLER applies the launch rule: part - 3 mm >= 2.0 mm/s x time since t_image (standstill included) + 2 mm,
    hand - 5 mm >= 2 mm; a missing key is a refusal. q_now and posture are required for leg 2: without q_now the path would start at the nominal joints."""
    c0 = time.perf_counter()
    if not isinstance(path, dict) or path.get('nominal') is not True or not {'geo', 'cad', 'settings', 'knots', 'T', 'q', 'x0_row', 'stop_row', 'posture', 'pelvis_pos', 'pelvis_quat', 'row0_s', 'slot_s', 'picture_s', 'still_s'} <= set(path):
        raise PathRefusal('missing input', 'path', detail='result of plan_nominal() expected, for leg 2 too: base_shift counts from its pelvis pose')
    geo = path['geo']
    if leg not in (1, 2):
        raise PathRefusal('missing input', 'leg', detail=repr(leg))
    _need(base_shift=(base_shift, ((6,),)), W_measured=(W_measured, ((4, 4),)), t_image=(t_image, ((),)), pelvis_pos=(path.get('pelvis_pos'), ((3,),)), pelvis_quat=(path.get('pelvis_quat'), ((4,),)))
    if np.abs(base_shift[:3]).max() > MAX_SHIFT[0] or np.abs(base_shift[3:]).max() > MAX_SHIFT[1]:
        raise PathRefusal('missing input', 'base_shift', detail='larger than %.1f m or %.1f rad' % MAX_SHIFT)
    row0_s, slot_s = path['row0_s'] if row0_s is None else row0_s, path['slot_s'] if slot_s is None else slot_s; picture_s = path['picture_s'] if picture_s is None else picture_s; still_s = path['still_s'] if still_s is None else still_s; _slot(row0_s, slot_s); _waits(picture_s, still_s); hold_s = float(picture_s + row0_s)      # length of the 0.20 m stop
    if t_start is not None:
        _need(t_start=(t_start, ((),)))
        if float(t_start) - float(t_image) < row0_s - 1e-6:        # measurement and correction need this time: an earlier value is not the time of row 0
            raise PathRefusal('missing input', 't_start', value=float(t_start) - float(t_image), limit=float(row0_s), detail='less than %.1f s after t_image' % row0_s)
    if leg == 2 or q_now is not None:
        _need(q_now=(q_now, ((9,),)))
    if leg == 2 and posture is None:
        raise PathRefusal('missing input', 'posture', detail='required for leg 2')
    posture = path['posture'] if posture is None else posture; _inputs(geo, posture, W_measured, 'W_measured'); posture = {k: posture[k] for k in geo.posture_joints}; _grasp(geo, posture, W_measured)
    r = _correct(geo, path, base_shift, W_measured, t_image, leg=leg, q_now=q_now, posture=posture, latency=float(row0_s) if t_start is None else float(t_start) - float(t_image), hold_s=hold_s, still_s=float(still_s))
    if not r['ok']:
        _raise(r)
    r['geo'] = geo; rel = _released(geo, r, float(r['t_end_from_image']), float(still_s), release_rule, lowering=False) if leg == 2 else None; end = r['stop_row'] if leg == 1 else len(r['q']) - 1; rows = np.unique(np.r_[np.arange(0, end, 5), end]); t = float(r['t_stop_from_image'] if leg == 1 else r['t_end_from_image'])
    margins = raw_distances(geo, r, rows, r.pop('low', None)); longest = (min(margins['part_y+'], margins['part_y-'], margins['part_z-']) - PART_MM - MEAS_ERR) / DRIFT - t - float(row0_s)
    return dict(path=r, command=command(r), planning_ticks=int(round(1e3 * slot_s)), wall_ms=math.ceil(1e3 * (time.perf_counter() - c0)), t_to_x0_s=float(r['t_x0_from_image']) if leg == 1 else None,
                t_to_stop_s=t, t_to_stop_end_s=t + (hold_s if leg == 1 else float(still_s)), margins_mm=margins, picture_max_s=float(longest) if leg == 1 else None, release=rel)
