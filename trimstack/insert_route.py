"""Arm and waist route for inserting the trim into slot D01 (simulation only).

plan() returns a joint route (seven right-arm joints and the waist yaw joint) that carries the
in-hand part along the nominal part path, for a measured pelvis pose with both feet planted.

Policy-legal inputs only:
  base_xyyaw   measured pelvis x, y and yaw in the rack frame (metres, radians)
  wrist_T_part in-hand estimate, 4x4 (part pose = wrist pose @ wrist_T_part)
  fingers      finger encoder angles as a dict keyed by joint name
Model: the approved workcell model TRIM_ROOT/g1_free.xml, opened read only.
Part path: nominal part poses in the rack frame, a table in TRIM_ROUTE_DATA/part_path.npz.
Warm starts: stored route chains in TRIM_ROUTE_DATA/*.npz (optional).
No simulation state, trajectory, run store or scene randomisation is read.

Convention: body-frame rotation residual rv(R_cur.T @ R_tgt) * 200 (per rad) and position residual
in millimetres, as in the earlier search.
"""
import os
import time

import numpy as np
import mujoco as mj
from scipy.optimize import least_squares

ARM_JOINTS = ('right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint',
              'right_elbow_joint', 'right_wrist_roll_joint', 'right_wrist_pitch_joint',
              'right_wrist_yaw_joint')
WAIST_YAW = 'waist_yaw_joint'
WAIST_ROLL = 'waist_roll_joint'
WAIST_PITCH = 'waist_pitch_joint'
FINGER_JOINTS = ('right_hand_thumb_0_joint', 'right_hand_thumb_1_joint', 'right_hand_thumb_2_joint',
                 'right_hand_middle_0_joint', 'right_hand_middle_1_joint',
                 'right_hand_index_0_joint', 'right_hand_index_1_joint')
WRIST_BODY = 'right_wrist_yaw_link'
PART_JOINT = 'part_S15_free'
PELVIS_Z = 0.775
WAIST_PITCH_Q = 0.005
ARM_MARGIN = np.array([0.03] * 6 + [0.2])      # joint-limit margins used by the earlier search
ARM_BARRIER = 0.25                              # margin below which a penalty starts
STEP_ARM, STEP_WAIST = 0.15, 0.08               # per-knot step limits
POS_TOL_MM, ROT_TOL_RAD = 0.5, 0.005            # knot acceptance
WRIST_TOL_MM, WRIST_TOL_DEG = 0.5, 0.1          # timed plan: refuse above this wrist error per knot
# Declared nominal posture for joints the route does not move (legs, left arm). Named joints,
# radians. The wrist pose does not depend on these, only the clearances do.
NOMINAL_POSTURE = {
    'left_shoulder_pitch_joint': 0.2, 'left_shoulder_roll_joint': 0.2, 'left_elbow_joint': 0.4,
    'left_hip_pitch_joint': -0.2, 'left_knee_joint': 0.4, 'left_ankle_pitch_joint': -0.2,
    'right_hip_pitch_joint': -0.2, 'right_knee_joint': 0.4, 'right_ankle_pitch_joint': -0.2,
}


def _rv(R):
    v = np.zeros(3)
    q = np.zeros(4)
    mj.mju_mat2Quat(q, np.ascontiguousarray(R).ravel())
    mj.mju_quat2Vel(v, q, 1.0)
    return v


def _quat_yaw(yaw):
    return np.array([np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)])


def _quat_rpy(roll, pitch, yaw):
    """MuJoCo quaternion (w, x, y, z) for Rz(yaw) Ry(pitch) Rx(roll)."""
    from scipy.spatial.transform import Rotation
    x, y, z, w = Rotation.from_euler('zyx', [yaw, pitch, roll]).as_quat()
    return np.array([w, x, y, z])


def pose_to_base6(T):
    """4x4 pelvis pose -> (x, y, z, roll, pitch, yaw) with Rz Ry Rx order."""
    from scipy.spatial.transform import Rotation
    yaw, pitch, roll = Rotation.from_matrix(np.asarray(T, float)[:3, :3]).as_euler('zyx')
    x, y, z = np.asarray(T, float)[:3, 3]
    return np.array([x, y, z, roll, pitch, yaw])


def base6_to_pose(b):
    from scipy.spatial.transform import Rotation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler('zyx', [b[5], b[4], b[3]]).as_matrix()
    T[:3, 3] = b[:3]
    return T


def _mat_to_quat(R):
    q = np.zeros(4)
    mj.mju_mat2Quat(q, np.ascontiguousarray(R).ravel())
    return q


def inhand_pose(W0, t, inhand=None):
    """Part pose in the wrist frame at trajectory time t: W0 rotated about the wrist-frame axis
    through the wrist-frame pivot by rate*t (rad). inhand None or rate 0 returns W0 unchanged."""
    W0 = np.asarray(W0, float)
    if not inhand or not inhand.get('rate'):
        return W0
    from scipy.spatial.transform import Rotation
    ax = np.asarray(inhand['axis'], float)
    ax = ax / np.linalg.norm(ax)
    p = np.asarray(inhand['pivot'], float)
    R = Rotation.from_rotvec(ax * float(inhand['rate']) * float(t)).as_matrix()
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p - R @ p
    return T @ W0


def _knot_times(t, Q, t_join, route_q):
    """Trajectory time of each route node: the sample on the route phase nearest to it."""
    idx = np.where(t >= t_join - 1e-9)[0]
    out = []
    for q in route_q:
        j = idx[int(np.argmin(np.abs(Q[idx] - q).max(axis=1)))]
        out.append(t[j])
    return np.asarray(out)


def gravity_inhand(W0, com_part, pivot, R_wrist, rate):
    """In-hand model from the moment of the part weight about the grip. All inputs are data a policy
    has: W0 part pose in the wrist frame, com_part the part centre of mass in the part frame (CAD),
    pivot the grip point in the wrist frame, R_wrist the wrist orientation in the world (from
    joint encoders). Returns the dict used by inhand_pose: axis = unit(r x g_wrist), r = COM minus
    pivot in the wrist frame, rate given in rad/s (the sign and size are not derived here)."""
    com_wrist = np.asarray(W0, float)[:3, :3] @ np.asarray(com_part, float) + np.asarray(W0, float)[:3, 3]
    g_wrist = np.asarray(R_wrist, float).T @ np.array([0.0, 0.0, -1.0])
    r = com_wrist - np.asarray(pivot, float)
    tau = np.cross(r, g_wrist)
    n = np.linalg.norm(tau)
    if n < 1e-9:
        raise ValueError('grip is on the COM line: no gravity moment about the grip')
    return {'axis': tau / n, 'pivot': np.asarray(pivot, float), 'rate': float(rate)}


class Workcell:
    """Kinematic and clearance model of the approved G1 workcell (read only)."""

    def __init__(self, root=None, waist_bound=0.6, posture=None):
        root = root or os.environ['TRIM_ROOT']
        self.m = m = mj.MjModel.from_xml_path(os.path.join(root, 'g1_free.xml'))
        self.d = d = mj.MjData(m)
        self.W = m.body(WRIST_BODY).id
        self.arm_adr = [int(m.jnt_qposadr[m.joint(n).id]) for n in ARM_JOINTS]
        self.arm_dof = [int(m.jnt_dofadr[m.joint(n).id]) for n in ARM_JOINTS]
        self.wy_q = int(m.joint(WAIST_YAW).qposadr[0])
        self.wy_dof = int(m.joint(WAIST_YAW).dofadr[0])
        self.wr_q = int(m.joint(WAIST_ROLL).qposadr[0])
        self.wp_q = int(m.joint(WAIST_PITCH).qposadr[0])
        self.fing_q = [int(m.joint(n).qposadr[0]) for n in FINGER_JOINTS]
        self.pq = int(m.joint(PART_JOINT).qposadr[0])
        lo = m.jnt_range[[m.joint(n).id for n in ARM_JOINTS], 0]
        hi = m.jnt_range[[m.joint(n).id for n in ARM_JOINTS], 1]
        self.waist_bound = float(waist_bound)
        self.B0 = np.r_[lo + ARM_MARGIN, -self.waist_bound]
        self.B1 = np.r_[hi - ARM_MARGIN, self.waist_bound]
        self.WR = np.array([1.0] * 7 + [2.0])
        # nominal template posture (declared, not from any recording)
        self.q_template = m.qpos0.copy()
        for name, val in {**NOMINAL_POSTURE, **(posture or {})}.items():
            self.q_template[int(m.joint(name).qposadr[0])] = val
        self._geoms()

    def _geoms(self):
        m = self.m
        name = lambda b: m.body(b).name
        col = lambda k: bool(m.geom_contype[k] | m.geom_conaffinity[k])
        ngeom = m.ngeom
        bodies = [b for b in range(m.nbody) if name(b).startswith('right_') and any(
            s in name(b) for s in ('shoulder', 'elbow', 'wrist', 'hand'))]
        torso = [b for b in range(m.nbody) if name(b) in (
            'pelvis', 'torso_link', 'waist_yaw_link', 'waist_roll_link', 'head_link')
            or name(b).startswith('left_') or (name(b).startswith('right_') and any(
                s in name(b) for s in ('hip', 'knee', 'ankle')))]
        part_b = m.body('part_S15').id
        self.arm_g = [k for k in range(ngeom) if m.geom_bodyid[k] in bodies and col(k)]
        self.body_g = [k for k in range(ngeom) if m.geom_bodyid[k] in torso and col(k)]
        self.rack_g = [k for k in range(ngeom) if m.geom(k).name.startswith('target_') and col(k)]
        self.src_g = [k for k in range(ngeom) if m.geom(k).name.startswith('source_') and col(k)]
        self.part_g = [k for k in range(ngeom) if m.geom_bodyid[k] == part_b and col(k)]
        self.ft = np.zeros(6)
        self.waist_rp = (0.0, WAIST_PITCH_Q)   # waist roll, pitch held fixed (not IK variables)

    # ---- state -------------------------------------------------------------------------
    def set_state(self, base, arm, waist, fingers=None, part=None):
        m, d = self.m, self.d
        d.qpos[:] = self.q_template
        if len(base) == 6:     # x, y, z, roll, pitch, yaw (pelvis lean)
            d.qpos[0:3] = base[0:3]
            d.qpos[3:7] = _quat_rpy(base[3], base[4], base[5])
        else:                  # x, y, yaw on the level pelvis height
            d.qpos[0:3] = [base[0], base[1], PELVIS_Z]
            d.qpos[3:7] = _quat_yaw(base[2])
        d.qpos[self.arm_adr] = arm
        d.qpos[self.wy_q] = waist
        d.qpos[self.wr_q] = self.waist_rp[0]
        d.qpos[self.wp_q] = self.waist_rp[1]
        if fingers is not None:
            d.qpos[self.fing_q] = fingers
        if part is not None:
            d.qpos[self.pq:self.pq + 3] = part[:3, 3]
            d.qpos[self.pq + 3:self.pq + 7] = _mat_to_quat(part[:3, :3])
        mj.mj_kinematics(m, d)

    def set_posture(self, values):
        """Joint encoder values (name -> radian) for joints the route does not move (legs, left
        arm, ...). Overrides the declared nominal posture."""
        for name, val in values.items():
            self.q_template[int(self.m.joint(name).qposadr[0])] = float(val)
            if name == WAIST_ROLL:
                self.waist_rp = (float(val), self.waist_rp[1])
            elif name == WAIST_PITCH:
                self.waist_rp = (self.waist_rp[0], float(val))

    def wrist(self):
        return self.d.xpos[self.W].copy(), self.d.xmat[self.W].reshape(3, 3).copy()

    def wrist_jac(self):
        m, d = self.m, self.d
        mj.mj_comPos(m, d)
        jp = np.zeros((3, m.nv))
        jr = np.zeros((3, m.nv))
        mj.mj_jacBody(m, d, jp, jr, self.W)
        cols = self.arm_dof + [self.wy_dof]
        return jp[:, cols], jr[:, cols]

    def sval(self, arm, base):
        """Smallest singular value of the wrist Jacobian over the seven arm joints."""
        self.set_state(base, arm, 0.0)
        jp, jr = self.wrist_jac()
        return float(np.linalg.svd(np.vstack([jp, jr])[:, :7], compute_uv=False)[-1])

    # ---- clearances ----------------------------------------------------------------------
    def _mind(self, A, B, cap):
        """Smallest distance between geom sets A and B, capped at cap (metres).

        Bounding spheres filter the pairs in numpy; exact distances only for the survivors."""
        m, d = self.m, self.d
        if len(A) == 0 or len(B) == 0:
            return (cap, None)
        A = np.asarray(A)
        B = np.asarray(B)
        ra = np.where(m.geom_rbound[A] > 0, m.geom_rbound[A], 9.0)
        rb = np.where(m.geom_rbound[B] > 0, m.geom_rbound[B], 9.0)
        dd = np.linalg.norm(d.geom_xpos[A][:, None, :] - d.geom_xpos[B][None, :, :], axis=2)
        dd = dd - ra[:, None] - rb[None, :]
        best = (cap, None)
        for i, j in zip(*np.nonzero(dd <= cap)):
            a, c = int(A[i]), int(B[j])
            s = mj.mj_geomDistance(m, d, a, c, cap, self.ft)
            if s < best[0]:
                best = (s, m.body(m.geom_bodyid[a]).name + '/' + (m.geom(c).name or m.body(
                    m.geom_bodyid[c]).name))
        return best

    def clearances(self, base, arm, waist, wrist_T_part, fingers=None, cap=0.1):
        """Smallest distances: arm-body, arm-rack, part-rack, part-body, body-rack (metres)."""
        wrist_T = None
        self.set_state(base, arm, waist, fingers)
        wp, wR = self.wrist()
        wrist_T = np.eye(4)
        wrist_T[:3, :3] = wR
        wrist_T[:3, 3] = wp
        part = wrist_T @ wrist_T_part
        self.set_state(base, arm, waist, fingers, part=part)
        out = {}
        out['arm_body'] = self._mind(self.arm_g, self.body_g, cap)
        out['arm_rack'] = self._mind(self.arm_g, self.rack_g + self.src_g, cap)
        out['part_rack'] = self._mind(self.part_g, self.rack_g + self.src_g, cap)
        out['part_body'] = self._mind(self.part_g, self.body_g, cap)
        out['body_rack'] = self._mind(self.body_g, self.rack_g + self.src_g, cap)
        return out

    # ---- inverse kinematics ---------------------------------------------------------------
    def _ik(self, Tw, q0, base, reg):
        """Solve for arm and waist so the wrist reaches Tw; analytic Jacobian."""
        lo, hi = self.B0, self.B1
        WR = self.WR

        def resid(q):
            self.set_state(base, q[:7], q[7])
            p, R = self.wrist()
            e = np.r_[(p - Tw[:3, 3]) * 1e3, _rv(R.T @ Tw[:3, :3]) * 200.0]
            mrg = np.minimum(q[:7] - lo[:7], hi[:7] - q[:7])
            return np.r_[e, reg * (q - q0) * WR, reg * 2.0 * np.maximum(0, ARM_BARRIER - mrg)]

        def jac(q):
            self.set_state(base, q[:7], q[7])
            p, R = self.wrist()
            jp, jr = self.wrist_jac()
            J = np.zeros((6, 8))
            J[:3] = 1e3 * jp
            J[3:] = -200.0 * R.T @ jr
            Jb = np.zeros((7, 8))
            mrg = np.minimum(q[:7] - lo[:7], hi[:7] - q[:7])
            for j in range(7):
                if mrg[j] < ARM_BARRIER:
                    sign = 1.0 if (q[j] - lo[j]) <= (hi[j] - q[j]) else -1.0
                    Jb[j, j] = -2.0 * reg * sign
            return np.vstack([J, np.diag(reg * WR), Jb])

        x0 = np.clip(q0, lo + 1e-6, hi - 1e-6)
        s = least_squares(resid, x0, jac=jac, bounds=(lo, hi), xtol=1e-10, max_nfev=60,
                          method='trf')
        q = s.x
        p, R = self.wrist()
        perr = 1e3 * np.linalg.norm(p - Tw[:3, 3])
        rerr = np.linalg.norm(_rv(R.T @ Tw[:3, :3]))
        return q, perr, rerr

    def _ik_ok(self, Tw, q0, base):
        q, p, r = self._ik(Tw, q0, base, 0.05)
        if p > 0.4 or r > 0.005:
            q, p, r = self._ik(Tw, q, base, 0.0005)
        return q, p, r

    def continue_route(self, q_start, knots, targets, base):
        """Continue from a solved knot in order; return (solutions, stop) where stop is None if
        all knots were reached, else (knot, reason)."""
        out = []
        prev = q_start
        for k, Tw in zip(knots, targets):
            q, p, r = self._ik_ok(Tw, prev, base)
            if p > POS_TOL_MM or r > ROT_TOL_RAD:
                reason = f'pose {p:.2f} mm {np.degrees(r):.2f} deg'
                return out, (k, reason)
            mrg = np.minimum(q - self.B0, self.B1 - q)
            if np.any(mrg[:7] < 2e-3):
                j = int(np.argmin(mrg[:7]))
                return out, (k, f'joint limit {ARM_JOINTS[j]}')
            if np.abs(q[:7] - prev[:7]).max() > STEP_ARM:
                return out, (k, f'arm step {np.abs(q[:7] - prev[:7]).max():.3f}')
            if abs(q[7] - prev[7]) > STEP_WAIST:
                return out, (k, f'waist step {abs(q[7] - prev[7]):.3f}')
            out.append(q)
            prev = q
        return out, None

    # ---- search --------------------------------------------------------------------------
    def branch_search(self, base, targets, knots, mid_index, warm, n_random, seed):
        """Route search from a middle knot, both ends. Returns (complete routes, starts)."""
        rng = np.random.default_rng(seed)
        lo, hi = self.B0, self.B1
        seeds = [np.asarray(w, float) for w in warm]
        seeds += [lo + (hi - lo) * rng.random(8) for _ in range(n_random)]
        starts = []
        for s0 in seeds:
            q, p, r = self._ik(targets[mid_index], s0, base, 0.0005)
            if p < 0.5 and r < 0.005 and all(np.abs(q - s).max() > 0.15 for s in starts):
                starts.append(q)
        complete = []
        stops = []
        for q in starts:
            fwd, sf = self.continue_route(q, knots[mid_index + 1:], targets[mid_index + 1:], base)
            bwd, sb = self.continue_route(q, knots[:mid_index][::-1], targets[:mid_index][::-1],
                                          base)
            if len(fwd) == len(knots) - mid_index - 1 and len(bwd) == mid_index:
                complete.append(np.array(bwd[::-1] + [q] + fwd))
            else:
                # forward and backward stops as (knot, reason); None where that side completed
                stops.append({'start_knot': int(knots[mid_index]), 'fwd': sf, 'bwd': sb})
        self.last_stops = stops
        return complete, len(seeds)


MID_KNOT = 57


class Planner:
    """plan() for the D01 insertion. Build once (about 1 s), then plan per measured stance."""

    def __init__(self, root=None, data_dir=None, waist_bound=0.6, posture=None):
        data_dir = data_dir or os.environ['TRIM_ROUTE_DATA']
        self.cell = Workcell(root, waist_bound=waist_bound, posture=posture)
        z = np.load(os.path.join(data_dir, 'part_path.npz'))
        self.knots = np.asarray(z['knot'], int)
        self.path = np.asarray(z['T'], float)           # nominal part poses, rack frame
        self.mid = int(np.where(self.knots == MID_KNOT)[0][0])
        self.warm = []
        for name in sorted(os.listdir(data_dir)):
            if name.startswith('chain_') and name.endswith('.npz'):
                c = np.load(os.path.join(data_dir, name))
                self.warm.append((np.asarray(c['arm'], float), np.asarray(c['waist_yaw'], float)))

    def targets(self, wrist_T_part):
        inv = np.linalg.inv(np.asarray(wrist_T_part, float))
        return [T @ inv for T in self.path]

    def plan(self, base_xyyaw, wrist_T_part, fingers=None, n_random=40, seed=3, extra_warm=()):
        t0 = time.time()
        base = np.asarray(base_xyyaw, float)
        tg = self.targets(wrist_T_part)
        seeds = []
        for arm, waist in list(self.warm) + list(extra_warm):
            seeds.append(np.r_[arm[self.mid], waist[self.mid]])
        # 1) warm start from stored chains, 2) fallback branch search
        complete, starts = self.cell.branch_search(
            base, tg, self.knots, self.mid, seeds, 0, seed)
        method = 'warm'
        if not complete:
            complete, s2 = self.cell.branch_search(
                base, tg, self.knots, self.mid, [], n_random, seed)
            starts += s2
            method = 'branch'
        if not complete:
            return {'ok': False, 'reason': 'not found', 'starts': starts,
                    'seconds': time.time() - t0}
        best = None
        for route in complete:
            c = self._summary(route, base, wrist_T_part, fingers)
            if best is None or c['score'] > best['score']:
                best = c
        best.update(ok=True, method=method, starts=starts, knots=self.knots,
                    seconds=time.time() - t0)
        return best

    # ---- split planning: plan_ahead (background) and adapt (after the stance is measured) ----
    def _geo_ids(self):
        c = self.cell
        return sorted(set(c.arm_g) | set(c.body_g) | set(c.rack_g) | set(c.src_g) | set(c.part_g))

    def _geo_state(self, base, q, W, F):
        """Geom centres and rotations for the planned / adapted state (after the part is set)."""
        c = self.cell
        c.set_state(base, q[:7], q[7], F)
        p, R = c.wrist()
        part = np.eye(4); part[:3, :3] = R; part[:3, 3] = p
        part = part @ W
        c.set_state(base, q[:7], q[7], F, part=part)
        ids = self._ids
        return {'pos': c.d.geom_xpos[ids].copy(), 'mat': c.d.geom_xmat[ids].reshape(-1, 3, 3).copy()}

    def _knot_pairs(self, base, q, W, F, cap=0.1):
        """Pairs closer than cap at this state: (a, c, class, distance)."""
        c = self.cell
        geo = self._geo_state(base, q, W, F)   # state now set
        classes = (('arm_body', c.arm_g, c.body_g), ('arm_rack', c.arm_g, c.rack_g + c.src_g),
                   ('part_rack', c.part_g, c.rack_g + c.src_g), ('part_body', c.part_g, c.body_g),
                   ('body_rack', c.body_g, c.rack_g + c.src_g))
        out = []
        for name_, A, B in classes:
            if not A or not B:
                continue
            m, d = c.m, c.d
            A_ = np.asarray(A); B_ = np.asarray(B)
            ra = np.where(m.geom_rbound[A_] > 0, m.geom_rbound[A_], 9.0)
            rb = np.where(m.geom_rbound[B_] > 0, m.geom_rbound[B_], 9.0)
            dd = np.linalg.norm(d.geom_xpos[A_][:, None] - d.geom_xpos[B_][None], axis=2) - ra[:, None] - rb[None]
            for i, j in zip(*np.nonzero(dd <= cap)):
                a, cc = int(A_[i]), int(B_[j])
                out.append((a, cc, name_, float(mj.mj_geomDistance(m, d, a, cc, cap, c.ft))))
        return out, geo

    def plan_ahead(self, base_xyyaw, wrist_T_part, fingers, arm_now, waist_now, posture=None,
                   n_random=40, seed=3, rrt_time=60.0):
        """Plan for the expected stance. Returns the route, the lead-in path and a table of the
        close pairs at every knot (used by adapt). Runs in the background during the walk."""
        t0 = time.time()
        if posture:
            self.cell.set_posture(posture)
        base = np.asarray(base_xyyaw, float)
        W = np.asarray(wrist_T_part, float)
        F = None if fingers is None else np.asarray(fingers, float)
        self._ids = self._geo_ids()
        q_now = np.r_[np.asarray(arm_now, float), float(waist_now)]
        ok, worst, _ = _ok_state(self.cell, base, q_now, W, F, LEADIN_RULES)
        if not ok:
            bad = [k for k in LEADIN_RULES if worst[k] < LEADIN_RULES[k]]
            return {'ok': False, 'stage': 'start', 'reason': 'start clearance %s' % bad,
                    'seconds': time.time() - t0}
        r = self.plan(base, W, F, n_random=n_random, seed=seed)
        if not r['ok']:
            return {'ok': False, 'stage': 'route', 'reason': r['reason'], 'starts': r['starts'],
                    'seconds': time.time() - t0}
        route_q = np.c_[r['arm'], r['waist_yaw']]
        lead, tries, why = rrt_connect(self.cell, base, q_now, route_q[0], W, F,
                                       rules=LEADIN_RULES, seed=seed, time_limit=rrt_time)
        if lead is None:
            return {'ok': False, 'stage': 'lead-in', 'reason': why, 'rrt_tries': tries,
                    'seconds': time.time() - t0}
        table = []
        geo = []
        for q in route_q:
            pr, gs = self._knot_pairs(base, q, W, F)
            table.append(pr); geo.append(gs)
        return {'ok': True, 'stage': 'planned', 'route_q': route_q, 'lead': [np.asarray(x_, float) for x_ in lead],
                'base': base, 'W': W, 'F': F, 'table': table, 'geo': geo, 'knots': self.knots,
                'route_method': r['method'], 'rrt_tries': tries, 'seconds': time.time() - t0}

    def adapt(self, plan, measured_base_xyyaw, wrist_T_part_now, fingers_now, max_delta=0.03,
              step_check=True):
        """Re-solve the planned route for the measured stance and the current in-hand estimate,
        then check every knot. Pairs are bounded from the planned table (conservative bound from
        the geom displacement), exact distances only where the bound does not clear the rule."""
        t0 = time.time()
        if not plan.get('ok'):
            return {'ok': False, 'stage': 'plan', 'reason': 'no plan: ' + str(plan.get('reason'))}
        base = np.asarray(measured_base_xyyaw, float)
        W = np.asarray(wrist_T_part_now, float)
        F = None if fingers_now is None else np.asarray(fingers_now, float)
        c = self.cell
        route0 = plan['route_q']; knots = self.knots; mid = self.mid
        self._ids = self._geo_ids()
        tg = self.targets(W)
        # IK at the middle knot from the planned chain, then continue both ways (warm start)
        q, pe, re = c._ik_ok(tg[mid], route0[mid], base)
        if pe > POS_TOL_MM or re > ROT_TOL_RAD:
            return {'ok': False, 'stage': 'route', 'reason': 'middle knot not reached (%.2f mm)' % pe,
                    'seconds': time.time() - t0}
        fwd, sf = c.continue_route(q, knots[mid + 1:], tg[mid + 1:], base)
        bwd, sb = c.continue_route(q, knots[:mid][::-1], tg[:mid][::-1], base)
        if sf is not None or sb is not None:
            st = sf if sf is not None else sb
            return {'ok': False, 'stage': 'route', 'reason': 'knot %d: %s' % st,
                    'seconds': time.time() - t0}
        new_q = np.array(bwd[::-1] + [q] + fwd)
        # clearance per knot: exact distances for the pairs that were close in the plan; for all
        # other pairs (planned farther than 0.1 m) the worst case from the group displacements.
        cls_groups = {'arm': c.arm_g, 'body': c.body_g, 'part': c.part_g,
                      'rack': c.rack_g + c.src_g}
        pair_groups = {'arm_body': ('arm', 'body'), 'arm_rack': ('arm', 'rack'),
                       'part_rack': ('part', 'rack'), 'part_body': ('part', 'body'),
                       'body_rack': ('body', 'rack')}
        for i, qk in enumerate(new_q):
            geo_now = self._geo_state(base, qk, W, F)
            g0 = plan['geo'][i]
            ids = self._ids
            pos_of = {g: k for k, g in enumerate(ids)}
            dp = np.linalg.norm(geo_now['pos'] - g0['pos'], axis=1)
            Rr = np.einsum('nji,njk->nik', g0['mat'], geo_now['mat'])
            ang = np.array([np.linalg.norm(_rv(Ri)) for Ri in Rr])
            delta = dp + c.m.geom_rbound[ids] * ang
            delta[~np.isfinite(delta)] = 0.0
            dgroup = {}
            for gname, gl in cls_groups.items():
                dgroup[gname] = max([delta[pos_of[g]] for g in gl if g in pos_of] or [0.0])
            for pname, (x1, x2) in pair_groups.items():
                if dgroup[x1] + dgroup[x2] > 0.1 - ROUTE_RULES[pname]:
                    return {'ok': False, 'stage': 'route',
                            'reason': 'stance too far from plan: %s group shift %.1f mm at knot %d'
                                      % (pname, 1e3 * (dgroup[x1] + dgroup[x2]), knots[i]),
                            'seconds': time.time() - t0}
            for a_, cc, name_, d0 in plan['table'][i]:
                d1 = mj.mj_geomDistance(c.m, c.d, a_, cc, 0.1, c.ft)
                if d1 < ROUTE_RULES[name_]:
                    return {'ok': False, 'stage': 'route', 'reason': '%s %.1f mm at knot %d' % (name_, 1e3 * d1, knots[i]),
                            'seconds': time.time() - t0}
        # lead-in: blend the planned path onto the new goal, check every edge
        shift = new_q[0] - route0[0]
        lead = plan['lead']
        L = np.array(lead)
        w = np.linspace(0, 1, len(L))
        blend = L + w[:, None] * shift[None]
        for a_, b_ in zip(blend[:-1], blend[1:]):
            if not _edge_ok(c, base, a_, b_, W, F, LEADIN_RULES):
                return {'ok': False, 'stage': 'lead-in', 'reason': 'lead-in clearance on the adapted path',
                        'seconds': time.time() - t0}
        path = list(blend) + list(new_q[1:])
        traj = smooth_timelaw(path, vmax=HANDOVER_VMAX, amax=HANDOVER_AMAX, acc_check=HANDOVER_ACC_CHECK)
        if not traj['stats']['converged']:
            return {'ok': False, 'stage': 'time-law', 'reason': 'limits not met after retries', 'seconds': time.time() - t0}
        return {'ok': True, 'stage': 'adapted', 't': traj['t'], 'q': traj['q'], 'qd': traj['qd'],
                'qdd': traj['qdd'], 'duration_s': traj['stats']['duration_s'], 'stats': traj['stats'],
                'seconds': time.time() - t0}

    def plan_full(self, base_xyyaw, wrist_T_part, fingers, arm_now, waist_now, posture=None,
                  n_random=40, seed=3, rrt_time=60.0, inhand=None):
        """Lead-in from the measured arm and waist to the first knot, then the route. One joined
        trajectory at 100 Hz. Returns a dict with ok=True, or ok=False with the reason.
        inhand=None (or rate 0) keeps wrist_T_part fixed. Otherwise the part pose in the wrist
        frame is inhand_pose(wrist_T_part, t, inhand) at trajectory time t (lead-in planned at
        the start pose, clearances checked per sample with the pose at that time)."""
        t0 = time.time()
        if posture:
            self.cell.set_posture(posture)
        base = np.asarray(base_xyyaw, float)
        W = np.asarray(wrist_T_part, float)
        F = None if fingers is None else np.asarray(fingers, float)
        q_now = np.r_[np.asarray(arm_now, float), float(waist_now)]
        ok, worst, _ = _ok_state(self.cell, base, q_now, W, F, LEADIN_RULES)
        if not ok:
            bad = [k for k in LEADIN_RULES if worst[k] < LEADIN_RULES[k]]
            return {'ok': False, 'stage': 'start', 'reason': 'start clearance %s' % bad,
                    'seconds': time.time() - t0}
        r = self.plan(base, W, F, n_random=n_random, seed=seed)
        if not r['ok']:
            return {'ok': False, 'stage': 'route', 'reason': r['reason'], 'starts': r['starts'],
                    'seconds': time.time() - t0}
        route_q = np.c_[r['arm'], r['waist_yaw']]
        lead, tries, why = rrt_connect(self.cell, base, q_now, route_q[0], W, F,
                                       rules=LEADIN_RULES, seed=seed, time_limit=rrt_time)
        if lead is None:
            return {'ok': False, 'stage': 'lead-in', 'reason': why, 'rrt_tries': tries,
                    'seconds': time.time() - t0}
        out = self._join_and_check(base, lead, route_q, W, F, inhand, t0)
        out.update(route_method=r['method'], rrt_tries=tries)
        return out

    def _join_and_check(self, base, lead, route_q, W, F, inhand, t0, goal_old=None):
        """Join lead-in and route, time-law, then check clearances per phase at 10 Hz with the
        in-hand pose at each sample time. goal_old: lead-in goal before a route re-solve (the
        lead-in is blended onto route_q[0])."""
        lead = [np.asarray(x_, float) for x_ in lead]
        if goal_old is not None:
            shift = np.asarray(route_q[0], float) - np.asarray(goal_old, float)
            L = np.array(lead)
            w = np.linspace(0, 1, len(L))
            lead = list(L + w[:, None] * shift[None])
        path = lead + [np.asarray(x_, float) for x_ in route_q[1:]]
        traj = smooth_timelaw(path, vmax=HANDOVER_VMAX, amax=HANDOVER_AMAX, acc_check=HANDOVER_ACC_CHECK)
        if not traj['stats']['converged']:
            return {'ok': False, 'stage': 'time-law', 'reason': 'limits not met after retries', 'stats': traj['stats'], 'seconds': time.time() - t0}
        t, Q = traj['t'], traj['q']
        t_join = float(t[min(len(t) - 1, np.argmin(np.abs(Q - route_q[0]).max(axis=1)))])
        clear = {'lead_in': {}, 'route': {}}
        for i in range(0, len(t), 10):
            phase = 'lead_in' if t[i] <= t_join + 1e-9 else 'route'
            c = self.cell.clearances(base, Q[i, :7], Q[i, 7], inhand_pose(W, t[i], inhand), F)
            for k in ROUTE_RULES:
                v = c[k][0]
                clear[phase][k] = min(clear[phase].get(k, 1.0), v)
        ok_rules = {ph: all(clear[ph].get(k, 1.0) >= (LEADIN_RULES if ph == 'lead_in' else
                                                   ROUTE_RULES)[k] for k in (LEADIN_RULES if ph == 'lead_in' else ROUTE_RULES)) for ph in clear}
        out = {'ok': True, 'stage': 'done', 't': t, 'q': Q, 'qd': traj['qd'], 'qdd': traj['qdd'],
               't_join': t_join, 'duration_s': float(t[-1]), 'stats': traj['stats'],
               'clearance_mm': {ph: {k: round(1e3 * v, 1) for k, v in d.items()}
                                for ph, d in clear.items()},
               'phase_rules_met': ok_rules, 'route_q': np.asarray(route_q, float),
               'lead': [np.asarray(x_, float) for x_ in lead], 'seconds': time.time() - t0}
        if not all(ok_rules.values()):
            out['ok'] = False
            out['stage'] = 'clearance'
            out['reason'] = 'clearance rule not met in a phase: ' + ','.join(k for k, v in ok_rules.items() if not v)
        return out

    def knot_errors(self, base, route_q, targets):
        """Forward-kinematics wrist error per knot against the target wrist poses: (mm, deg)."""
        out = []
        for q, Tw in zip(route_q, targets):
            self.cell.set_state(base, q[:7], q[7])
            p, R = self.cell.wrist()
            dp = 1e3 * float(np.linalg.norm(p - Tw[:3, 3]))
            dr = float(np.degrees(np.linalg.norm(_rv(R.T @ Tw[:3, :3]))))
            out.append((dp, dr))
        return out

    def plan_timed(self, base_xyyaw, wrist_T_part, fingers, arm_now, waist_now, inhand,
                   posture=None, n_random=40, seed=3, rrt_time=60.0, n_iter=8, tol_s=0.05):
        """Time-varying in-hand pose. inhand = {'axis': wrist-frame axis, 'pivot': wrist-frame
        point, 'rate': rad/s}. The route knots are re-solved against the pose at the time each knot
        is reached, and the timing is iterated until the knot times change by less than tol_s."""
        t0 = time.time()
        # stage 1: fixed-pose route and lead-in (the in-hand clearance is judged after the re-solve)
        r = self.plan_full(base_xyyaw, wrist_T_part, fingers, arm_now, waist_now, posture=posture,
                           n_random=n_random, seed=seed, rrt_time=rrt_time, inhand=None)
        if not r.get('ok') and r.get('stage') != 'clearance':
            return r
        base = np.asarray(base_xyyaw, float)
        W = np.asarray(wrist_T_part, float)
        F = None if fingers is None else np.asarray(fingers, float)
        route_q = r['route_q']; lead = r['lead']; goal_old = route_q[0].copy()
        mid = self.mid; knots = self.knots
        iters = []
        for it in range(n_iter):
            tk = _knot_times(r['t'], r['q'], r['t_join'], route_q)
            Wk = [inhand_pose(W, tt, inhand) for tt in tk]
            tg = [T @ np.linalg.inv(Wi) for T, Wi in zip(self.path, Wk)]
            q_mid, pe, re = self.cell._ik_ok(tg[mid], route_q[mid], base)
            if pe > POS_TOL_MM or re > ROT_TOL_RAD:
                return {'ok': False, 'stage': 'route', 'reason': 'in-hand re-solve: middle knot %.2f mm' % pe,
                        'seconds': time.time() - t0}
            fwd, sf = self.cell.continue_route(q_mid, knots[mid + 1:], tg[mid + 1:], base)
            bwd, sb = self.cell.continue_route(q_mid, knots[:mid][::-1], tg[:mid][::-1], base)
            if sf is not None or sb is not None:
                st = sf if sf is not None else sb
                return {'ok': False, 'stage': 'route', 'reason': 'in-hand re-solve, knot %d: %s' % st,
                        'seconds': time.time() - t0}
            new_q = np.array(bwd[::-1] + [q_mid] + fwd)
            errs = self.knot_errors(base, new_q, tg)
            worst_mm = max(e[0] for e in errs); worst_deg = max(e[1] for e in errs)
            if worst_mm > WRIST_TOL_MM or worst_deg > WRIST_TOL_DEG:
                bad = [int(knots[i]) for i, e in enumerate(errs) if e[0] > WRIST_TOL_MM or e[1] > WRIST_TOL_DEG]
                return {'ok': False, 'stage': 'route', 'reason': 'wrist error %.2f mm %.3f deg at knots %s' % (worst_mm, worst_deg, bad[:8]),
                        'knot_errors': [(int(k), round(e[0], 3), round(e[1], 4)) for k, e in zip(knots, errs)],
                        'seconds': time.time() - t0}
            route_q = new_q
            r = self._join_and_check(base, lead, route_q, W, F, inhand, t0, goal_old=goal_old)
            if not r.get('ok'):
                return r
            goal_old = route_q[0].copy()
            tk_new = _knot_times(r['t'], r['q'], r['t_join'], route_q)
            change = float(np.abs(tk_new - tk).max())
            iters.append(change)
            if change < tol_s:
                break
        r['timing_iterations'] = iters
        r['seconds'] = time.time() - t0
        if not iters or iters[-1] > tol_s:
            r['ok'] = False
            r['stage'] = 'timing'
            r['reason'] = 'knot timing not converged (last change %.2f s)' % (iters[-1] if iters else -1)
        return r

    def _summary(self, route, base, wrist_T_part, fingers):
        cell = self.cell
        rows = {k: [] for k in ('arm_body', 'arm_rack', 'part_rack', 'part_body', 'body_rack')}
        for i in range(len(route)):
            c = cell.clearances(base, route[i][:7], route[i][7], wrist_T_part, fingers)
            for k in rows:
                rows[k].append(c[k][0])
        mins = {k: (float(np.min(v)), int(self.knots[int(np.argmin(v))]), 'see route')
                for k, v in rows.items()}
        sv = min(cell.sval(route[i][:7], base) for i in range(len(route)))
        jm = float(np.min(np.minimum(route[:, :7] - cell.B0[:7], cell.B1[:7] - route[:, :7])))
        # pass criteria: body to rack 30 mm, arm/hand/wrist to rack 5 mm, part to rack not
        # touching. arm-to-body has no stated rule and is reported only.
        score = min(mins['arm_rack'][0] - 0.005, mins['part_rack'][0],
                    mins['body_rack'][0] - 0.03)
        return {'arm': route[:, :7].copy(), 'waist_yaw': route[:, 7].copy(), 'clearance': mins,
                'joint_margin': jm, 'min_sv': sv, 'score': float(score)}


# ---- lead-in: carry posture to the first knot of a chain ---------------------------------
LEADIN_RULES = {'arm_body': 0.005, 'arm_rack': 0.005, 'body_rack': 0.030,
                'part_rack': 0.010, 'part_body': 0.010}
VMAX, AMAX = 0.5, 2.0                      # rad/s and rad/s^2 on every joint


def _ok_state(cell, base, q8, wrist_T_part, fingers, rules):
    c = cell.clearances(base, q8[:7], q8[7], wrist_T_part, fingers, cap=0.1)
    worst = {k: c[k][0] for k in rules}
    ok = all(worst[k] >= rules[k] for k in rules)
    return ok, worst, c


def _edge_ok(cell, base, qa, qb, wrist_T_part, fingers, rules, res=0.02):
    n = max(1, int(np.ceil(np.abs(qb - qa).max() / res)))
    for t in np.linspace(0, 1, n + 1)[1:]:
        q = qa + t * (qb - qa)
        if not _ok_state(cell, base, q, wrist_T_part, fingers, rules)[0]:
            return False
    return True


def rrt_connect(cell, base, q0, q1, wrist_T_part, fingers, rules=LEADIN_RULES, seed=1,
                max_iter=1500, step=0.08, time_limit=120.0):
    """RRT-Connect in the 8 joints (arm and waist yaw). Returns (path or None, tries, reason)."""
    t0 = time.time()
    rng = np.random.default_rng(seed)
    lo, hi = cell.B0, cell.B1
    for name, q in (('start', q0), ('goal', q1)):
        if not _ok_state(cell, base, q, wrist_T_part, fingers, rules)[0]:
            return None, 0, name + ' in collision'
    trees = [{'n': [np.asarray(q0, float)], 'p': [-1]}, {'n': [np.asarray(q1, float)], 'p': [-1]}]

    def extend(tr, q_to):
        nodes = tr['n']
        i = int(np.argmin([np.abs(n - q_to).max() for n in nodes]))
        d = q_to - nodes[i]
        L = np.abs(d).max()
        if L < 1e-9:
            return None
        qn = np.clip(nodes[i] + d * min(1.0, step / L), lo, hi)
        if _edge_ok(cell, base, nodes[i], qn, wrist_T_part, fingers, rules):
            nodes.append(qn); tr['p'].append(i)
            return len(nodes) - 1
        return None

    def branch(tr, k):
        out = []
        while k != -1:
            out.append(tr['n'][k]); k = tr['p'][k]
        return out[::-1]                      # root -> node

    a, b = 0, 1
    tries = 0
    for it in range(max_iter):
        if time.time() - t0 > time_limit:
            break
        tries += 1
        ia = extend(trees[a], lo + (hi - lo) * rng.random(8))
        if ia is not None:
            qn = trees[a]['n'][ia]
            while True:
                ib = extend(trees[b], qn)
                if ib is None:
                    break
                qb = trees[b]['n'][ib]
                if np.abs(qb - qn).max() < 1e-9 or (
                        np.abs(qb - qn).max() <= step and
                        _edge_ok(cell, base, qb, qn, wrist_T_part, fingers, rules)):
                    pa = branch(trees[a], ia)          # root_a -> qn
                    pb = branch(trees[b], ib)          # root_b -> qb
                    path = pa + pb[::-1] if a == 0 else pb + pa[::-1]   # q0 -> q1
                    path = _shortcut(cell, base, path, wrist_T_part, fingers, rules, rng)
                    return path, tries, None
        a, b = b, a
    return None, tries, 'not found in %d iterations / %.0f s' % (tries, time.time() - t0)


def _shortcut(cell, base, path, wrist_T_part, fingers, rules, rng, n=60):
    path = [np.asarray(p, float) for p in path]
    for _ in range(n):
        if len(path) < 3:
            break
        i, j = sorted(rng.choice(len(path), 2, replace=False))
        if j - i < 2:
            continue
        if _edge_ok(cell, base, path[i], path[j], wrist_T_part, fingers, rules):
            path = path[:i + 1] + path[j:]
    return path


def time_law(path, vmax=VMAX, amax=AMAX, dt=0.01, dq_max=0.005, smooth=7):
    """Time-parametrise a joint path with per-joint limits |dq/dt| <= vmax, |d2q/dt2| <= amax.

    The path is densified (max-norm step <= dq_max) and smoothed (moving average, window
    `smooth`, endpoints kept). With s the max-norm arc length, every |dq_j/ds| <= 1, so a joint
    speed is at most s'; a joint acceleration is |dq_j/ds| s'' + |d2q_j/ds2| s'^2. The passes
    use s' <= vmax, s'' <= amax/2 and s'^2 <= amax/(2 kappa), kappa = max_j |d2q_j/ds2|.
    The accelerations are then checked by finite differences on the sampled trajectory."""
    P = np.asarray(path, float)
    dense = [P[0]]
    for a_, b_ in zip(P[:-1], P[1:]):
        n = max(1, int(np.ceil(np.abs(b_ - a_).max() / dq_max)))
        for t in np.arange(1, n + 1) / n:
            dense.append(a_ + t * (b_ - a_))
    D = np.array(dense)
    if smooth and len(D) > smooth:
        k = smooth // 2
        Ds = D.copy()
        for i in range(k, len(D) - k):
            Ds[i] = D[i - k:i + k + 1].mean(axis=0)
        D = Ds
    ds = np.abs(np.diff(D, axis=0)).max(axis=1)
    keep = np.r_[True, ds > 1e-12]
    D = D[keep]
    ds = np.abs(np.diff(D, axis=0)).max(axis=1)
    s = np.r_[0, np.cumsum(ds)]
    n = len(s)
    T = np.gradient(D, s, axis=0)                     # dq/ds
    kappa = np.abs(np.gradient(T, s, axis=0)).max(axis=1)
    vcap = np.minimum(vmax, np.sqrt(amax / (2 * np.maximum(kappa, 1e-9))))
    v = np.minimum(vcap, vmax)
    v[0] = v[-1] = 0.0
    for i in range(n - 1):
        v[i + 1] = min(v[i + 1], np.sqrt(v[i] ** 2 + amax * (s[i + 1] - s[i])))
    for i in range(n - 2, -1, -1):
        v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + amax * (s[i + 1] - s[i])))
    seg = np.diff(s)
    dtseg = 2 * seg / np.maximum(v[:-1] + v[1:], 1e-9)
    tp = np.r_[0, np.cumsum(dtseg)]
    tt = np.arange(0, tp[-1] + 1e-12, dt)
    ss = np.interp(tt, tp, s)
    Q = np.stack([np.interp(ss, s, D[:, j]) for j in range(D.shape[1])], axis=1)
    vel = np.gradient(Q, tt, axis=0)
    acc = np.gradient(vel, tt, axis=0)
    # analytic joint accelerations on the profile: q'' = T s'' + T' s'^2 (per node, s'' from the
    # segment between nodes). Finite differences of the sampled path overstate at the node kinks.
    sdd = (v[1:] ** 2 - v[:-1] ** 2) / (2 * np.maximum(seg, 1e-12))
    sdd_node = np.r_[sdd[0], 0.5 * (sdd[1:] + sdd[:-1]), sdd[-1]]
    Tp = np.gradient(T, s, axis=0)
    a_node = T * sdd_node[:, None] + Tp * (v ** 2)[:, None]
    stats = {'duration_s': float(tp[-1]), 'max_joint_vel': float(np.abs(vel).max()),
             'max_joint_acc': float(np.abs(a_node).max()),
             'max_joint_acc_fd_dt01': float(np.abs(acc).max()),
             'joint_travel': (D[-1] - D[0]).tolist()}
    return tt, Q, stats


def contact_limited_fingers(cell, base, arm, waist, wrist_T_part, open_q, close_q, n=60,
                            touch=0.0005):
    """Close the fingers from open_q toward close_q (FINGER_JOINTS order) and stop at the first
    finger-to-part contact (distance <= touch, metres). Returns (fingers, fraction, touched)."""
    open_q = np.asarray(open_q, float)
    close_q = np.asarray(close_q, float)
    m = cell.m
    finger_g = [k for k in range(m.ngeom) if m.body(m.geom_bodyid[k]).name.startswith('right_hand_')
                and (m.geom_contype[k] | m.geom_conaffinity[k])]
    for s in np.linspace(0.0, 1.0, n):
        f = open_q + s * (close_q - open_q)
        cell.set_state(base, arm, waist, f)
        p, R = cell.wrist()
        part = np.eye(4)
        part[:3, :3] = R
        part[:3, 3] = p
        part = part @ np.asarray(wrist_T_part, float)
        cell.set_state(base, arm, waist, f, part=part)
        dmin = cell._mind(finger_g, cell.part_g, 0.01)[0]
        if dmin <= touch:
            return f, float(s), True
    return close_q.copy(), 1.0, False


ROUTE_RULES = {'arm_body': 0.005, 'arm_rack': 0.005, 'body_rack': 0.030,
               'part_rack': 0.0, 'part_body': 0.0}


def _densify(path, dq_max, smooth):
    P = np.asarray(path, float)
    dense = [P[0]]
    for a_, b_ in zip(P[:-1], P[1:]):
        n = max(1, int(np.ceil(np.abs(b_ - a_).max() / dq_max)))
        for t in np.arange(1, n + 1) / n:
            dense.append(a_ + t * (b_ - a_))
    D = np.array(dense)
    if smooth and len(D) > smooth:
        k = smooth // 2
        Ds = D.copy()
        for i in range(k, len(D) - k):
            Ds[i] = D[i - k:i + k + 1].mean(axis=0)
        D = Ds
    ds = np.abs(np.diff(D, axis=0)).max(axis=1)
    D = D[np.r_[True, ds > 1e-12]]
    return D


HANDOVER_VMAX = 0.45   # rad/s, joint speed peak
HANDOVER_AMAX = 2.0    # rad/s2, time-law limit
HANDOVER_ACC_CHECK = 1.8   # rad/s2, check on the sampled grid


def smooth_timelaw(path, vmax=VMAX, amax=AMAX, hz=100.0, dq_max=0.005, smooth=7,
                   acc_check=2.0, retries=6, pad_s=0.3, sigma_s=0.1):
    """Joined trajectory with C-infinity positions (cubic spline in arc length), rest at both ends.

    Holds of pad_s at the start and end are part of the arc-length profile, and the profile is
    Gaussian-smoothed over the whole padded time axis, so speed and acceleration are zero outside
    the motion and continuous at the joins. Limits: s' <= vmax, s'' <= amax/2 and
    s'^2 <= amax/(2 kappa); then the joint accelerations on the sampled grid (finite differences,
    checked on the padded grid) must stay below acc_check, otherwise the limit is reduced.
    Returns dict(t, q, qd, qdd, stats)."""
    from scipy.interpolate import CubicSpline
    D = _densify(path, dq_max, smooth)
    ds = np.abs(np.diff(D, axis=0)).max(axis=1)
    s = np.r_[0, np.cumsum(ds)]
    spl = CubicSpline(s, D, axis=0)
    kappa = np.abs(spl(s, 2)).max(axis=1)
    n_pad = int(round(pad_s * hz))
    a_lim = amax
    converged = False
    for attempt in range(retries + 1):
        a_used = a_lim
        vcap = np.minimum(vmax, np.sqrt(a_lim / (2 * np.maximum(kappa, 1e-9))))
        v = vcap.copy()
        v[0] = v[-1] = 0.0
        n = len(s)
        for i in range(n - 1):
            v[i + 1] = min(v[i + 1], np.sqrt(v[i] ** 2 + a_lim * (s[i + 1] - s[i])))
        for i in range(n - 2, -1, -1):
            v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + a_lim * (s[i + 1] - s[i])))
        seg = np.diff(s)
        dtseg = 2 * seg / np.maximum(v[:-1] + v[1:], 1e-9)
        tp = np.r_[0, np.cumsum(dtseg)]
        tt = np.arange(0, tp[-1] + 1e-12, 1.0 / hz)
        ss = np.interp(tt, tp, s)
        # holds: s = 0 before and s = s_end after; smooth the whole padded signal
        ss_full = np.r_[np.zeros(n_pad), ss, np.full(n_pad, s[-1])]
        sig = sigma_s * hz
        half = int(np.ceil(4 * sig))
        g = np.exp(-0.5 * (np.arange(-half, half + 1) / sig) ** 2)
        g /= g.sum()
        padded = np.r_[np.zeros(half), ss_full, np.full(half, s[-1])]
        ss_s = np.convolve(padded, g, mode='same')[half:-half]
        ss_s = np.clip(ss_s, 0.0, s[-1])
        t_full = np.arange(len(ss_s)) / hz
        vv = np.gradient(ss_s, t_full)
        aa = np.gradient(vv, t_full)
        Q = spl(ss_s)
        qd = spl(ss_s, 1) * vv[:, None]
        qdd = spl(ss_s, 2) * (vv ** 2)[:, None] + spl(ss_s, 1) * aa[:, None]
        fd = np.gradient(np.gradient(Q, t_full, axis=0), t_full, axis=0)
        fd_acc = np.abs(fd[5:-5]).max()
        over_v = np.abs(qd).max() > vmax * 1.001
        over_a = np.abs(qdd).max() > acc_check
        if fd_acc <= acc_check and not over_v and not over_a:
            converged = True
            break
        a_lim *= 0.85
    stats = {'duration_s': float(t_full[-1]), 'max_joint_vel': float(np.abs(qd).max()),
             'max_joint_acc': float(np.abs(qdd).max()), 'max_joint_acc_fd': float(fd_acc),
             'acc_limit_used': float(a_used), 'attempts': attempt + 1, 'pad_s': pad_s,
             'converged': converged,
             'joint_travel': (D[-1] - D[0]).tolist()}
    return {'t': t_full, 'q': Q, 'qd': qd, 'qdd': qdd, 'stats': stats}


