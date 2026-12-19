"""Destination insertion planner for a short trim (part1) into a D-slot opening. Simulation only.

Inputs are policy-legal: nominal design data (scene.json, CAD, reach.json), the robot model
(approach.xml, which already contains the source and destination racks), the robot's own joint
encoders at the end of the source pick, and estimates supplied by the caller (dock base pose,
in-hand transform, opening offsets). The planner never reads simulator ground truth.
Distances to racks and robot are queried only to check the planned path before it is commanded.

Geometry (Amendment 10, source orientation): the part's CAD long axis runs along world +x, with
the CAD y axis up (quat wxyz (0.7071, 0.7071, 0, 0), i.e. +90 degrees about x). The gripped end
is the -x end (the hand sits behind it). The leading +x end enters the mouth first. At align the
leading end stands FRONT_OFF_M outside the mouth. At the end of the insert the gripped end is
SETBACK_M inside the mouth, so the part is fully inside the opening.

Segments use the (name, duration, angles, ff) format of motion.Pick (motor order, 43 joints).
"""
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation, Slerp

from .motion import Unreachable, _Arm, _layout

FRONT_OFF_M = .030      # leading end stands this far outside the mouth at align
SETBACK_M = .006        # gripped end finishes this far INSIDE the mouth (source S13 placement: x=+0.006)
RAISE_S, ALIGN_S, INSERT_S = 1.65, .6, 2.70   # raise mirrors the 1.65 s turn; insert = withdraw
RELEASE_S, RETRACT_S, RETRACT_M, WALK_S = .6, 1.5, .25, 1.5
WALK_DROPS_M = (.25, .20, .15, .10, .05)   # walking posture: lower the empty wrist by the first reachable drop
N_RAISE, N_RAISE_PITCH, N_HOLD, N_INSERT, N_MOVE = 40, 24, 12, 120, 24
SQUEEZE_S, N_SQUEEZE = .5, 30   # extra closure before the raise (dev squeeze option)
PART_BODY, PART_GEOM = 'insert_part', 'insert_part_geom'
RACK_BODIES = ('target_cart', 'source_cart')
HAND_PREFIX = 'right_hand_'
WRIST_PARENT = 'right_wrist_yaw_link'   # the part is welded here; not a clearance partner
PART_QUERY_M = .05                       # distance queries are capped at this range
PUSH_STOP_M = .015          # push variant: insert stops where hand-to-rack clearance first falls below this
PUSH_S = .6                 # push variant: push segment duration
PUSH_BACK_M = .05           # push variant: retract after release, then the push starts from here
PUSH_CLEAR_MIN_MM = 5.      # push variant: an offset is accepted only if the hand keeps this clearance everywhere
PUSH_FRAC = .5             # push variant: finger closure during the push (0 open, 1 closed)
N_PUSH = 60
PUSH_MAX_M = .40                 # palm push: search range for the contact origin
LIMP_RAMP_S = .3                 # limp release: finger gains ramp to zero over this
LIMP_HOLD_S = .3                 # limp release: wrist still before the withdraw
LIMP_BACK_M = .06                # limp release: withdraw distance (60 mm)
LIMP_SPEED_M_S = .02             # limp release: withdraw speed (<= 20 mm/s)
PUSH_REACH_TOL_M = .003          # the palm must reach the setback to within this
LOWER_S = .8                     # place: lower-to-contact segment (hover -> floor backstop)
N_LOWER = 24
RELEASE_OPEN_S = 1.0            # place: slow open, index/middle first, thumb last
N_RELEASE = 40
SETTLE_S = .5                   # place: settle after release, before any push
PARTNER_TARGET_MM = 31.   # place (lean): partner-side clearance target (rule >= 29.9 mm)
SUPPORT_TOL_MM = .5             # bottom within this of the slot floor counts as floor-supported
ROT_X_90 = Rotation.from_rotvec([np.pi / 2, 0., 0.]).as_matrix()  # quat wxyz (0.7071, 0.7071, 0, 0)


def _cad(root, part_id):
    """Convex hull vertices (part frame), bounding box, and the scene part record."""
    scene = json.loads((Path(root) / 'scene.json').read_text())
    part = [p for p in scene['parts'] if p['id'] == part_id][0]
    raw = np.fromfile(Path(root) / part['visual'], offset=84,
                      dtype=[('normal', '<f4', (3,)), ('xyz', '<f4', (3, 3)), ('tag', '<u2')])
    V = np.unique(raw['xyz'].astype(float).reshape(-1, 3), axis=0)
    hull = ConvexHull(V)
    return V[hull.vertices], V.min(0), V.max(0), part


def _insert_model(root, part_id):
    """approach.xml plus one massless convex part body welded to the right wrist.

    The part geom has no contacts (contype = conaffinity = 0). Clearance to racks and robot is
    measured with explicit distance queries, so the hand grip never needs a contact mask."""
    spec = mj.MjSpec.from_file(str(Path(root) / 'approach.xml'))
    hull, lo, hi, part = _cad(root, part_id)
    spec.add_mesh(name=PART_GEOM + '_mesh', uservert=hull.flatten().tolist())
    body = spec.body(WRIST_PARENT).add_body(name=PART_BODY, pos=[0., 0., 0.], quat=[1., 0., 0., 0.])
    body.add_geom(name=PART_GEOM, type=mj.mjtGeom.mjGEOM_MESH, meshname=PART_GEOM + '_mesh',
                  density=1e-9, contype=0, conaffinity=0)
    return spec.compile(), lo, hi, part


def _undo_turn(R_part_hold):
    """Reverse of the downward turn. The turn pitches the wrist about world y from a pre-turn pose.

    Returns (R_pre, pitch): the part orientation with the long axis horizontal along +x, and the
    pitch about world y that the turn applied. The residual roll is then corrected to ROT_X_90."""
    best = None
    for th in np.linspace(0., np.pi, 3601):
        R = _rot_y_world(-th) @ R_part_hold
        err = np.linalg.norm(R[:, 0] - np.array([1., 0., 0.]))
        if best is None or err < best[0]:
            best = (err, th, R)
    _, th, R_pre = best
    return R_pre, th


def _rot_y_world(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])


def mj_quat_to_mat(quat):
    out = np.empty(9)
    mj.mju_quat2Mat(out, np.ascontiguousarray(quat, dtype=float))
    return out.reshape(3, 3)


def _quat_wxyz(R):
    x, y, z, w = Rotation.from_matrix(R).as_quat()
    return np.array([w, x, y, z])


class InsertPlanner:
    """Plan one insertion from an estimated dock base and an estimated in-hand transform.

    base:       7-vector pelvis pose (x, y, z, quat wxyz) of the dock estimate.
    torso_end:  optional waist triple (qpos 19:22) that the torso sweeps to during the insert.
    mouth_x, y_c, z_c: estimated mouth plane and opening centre (default: nominal scene.json).
    """

    def __init__(self, root, dest_slot, base, *, torso_align=None, torso_end=None, mouth_x=0., y_c=None,
                 z_c=None, part_id='part1'):
        self.root = Path(root)
        _, slots, _ = _layout(self.root)
        op = slots[dest_slot]
        if not op['mode'].startswith('insert') or 'part1' not in op.get('compatible', []):
            raise ValueError('slot %s is not a part1 insertion opening' % dest_slot)
        self.slot = dest_slot
        self.floor_z = float(op['floor_m'])
        # pos[0] is the mouth plane (the floor runs from it to pos0 + size0), pos[1] the centre
        self.slot_xy = [(float(op['pos'][0]), float(op['pos'][0]) + float(op['size'][0])),
                        (float(op['pos'][1]) - float(op['size'][1]) / 2, float(op['pos'][1]) + float(op['size'][1]) / 2)]
        self.y_c = float(op['pos'][1] if y_c is None else y_c)
        self.z_c = float(op['pos'][2] if z_c is None else z_c)
        self.mouth_x = float(mouth_x)
        self.base = np.asarray(base, float).copy()
        self.torso_align = None if torso_align is None else np.asarray(torso_align, float)
        self.torso_end = None if torso_end is None else np.asarray(torso_end, float)
        self.m, self.lo, self.hi, self.part = _insert_model(self.root, part_id)
        if np.abs(self.lo + self.hi).max() > 1e-3:
            raise ValueError('CAD origin is not at the bounding-box centre')
        self.mass = float(self.part['mass_kg'])
        self.com = np.asarray(self.part['com_m'], float)
        self.part_body = self.m.body(PART_BODY).id
        self.part_geom = self.m.geom(PART_GEOM).id
        self.arm = self._bind_arm()
        self.rack_geoms, self.robot_geoms, self.hand_geoms = [], [], []
        self.palm_geoms = []
        for g in range(self.m.ngeom):
            name = self.m.body(self.m.geom_bodyid[g]).name
            if g in (self.part_geom, self.arm.floor) or name == 'world':
                continue
            if name in RACK_BODIES:
                self.rack_geoms.append(g)
            elif name.startswith(HAND_PREFIX) or name == WRIST_PARENT:
                # hand and palm collision geoms (the palm is on the wrist link); visual-only geoms are skipped
                if self.m.geom_contype[g] or self.m.geom_conaffinity[g]:
                    self.hand_geoms.append(g)
                    if name == WRIST_PARENT:
                        self.palm_geoms.append(g)
            elif not name.startswith(HAND_PREFIX) and name != WRIST_PARENT:
                self.robot_geoms.append(g)
        self.report = {}
        self._seeds = np.random.default_rng(20261218).uniform(.03, .97, size=(40, 7))

    def _bind_arm(self):
        """The _Arm bookkeeping (gains, limits, motor order, finger names) on the augmented model."""
        arm = _Arm(self.root)           # cached approach model, used only for its tables
        m = self.m
        arm.m, arm.d = m, mj.MjData(m)
        arm.J = np.empty((6, m.nv))
        arm.hand = m.body(WRIST_PARENT).id
        arm.pelvis = m.body('pelvis').id
        arm.feet = [m.body(k + '_ankle_roll_link').id for k in ('left', 'right')]
        arm.floor = m.geom('floor').id
        arm.motor = m.actuator_trnid[:, 0]
        arm.order = m.jnt_qposadr[arm.motor] - 7
        arm.limit = m.jnt_actfrcrange[arm.motor, 1].copy()
        arm.ranges = m.jnt_range[30:37].T
        arm.fingers = [m.joint(i).name for i in range(m.njnt - 7, m.njnt)]
        return arm

    # ---- kinematics ---------------------------------------------------------------------
    def set_in_hand(self, T_wrist_part):
        T = np.asarray(T_wrist_part, float)
        if T.shape != (4, 4) or not np.isfinite(T).all() or abs(np.linalg.det(T[:3, :3]) - 1) > 1e-3:
            raise ValueError('T_wrist_part must be a finite SE(3) matrix')
        self.T_wp = T
        self.m.body_pos[self.part_body] = T[:3, 3]
        self.m.body_quat[self.part_body] = _quat_wxyz(T[:3, :3])

    def _fk(self, q):
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        return d.xpos[self.arm.hand].copy(), d.xmat[self.arm.hand].reshape(3, 3).copy()

    def _part_pose(self, q):
        p, R = self._fk(q)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, p
        return T @ self.T_wp

    def _wrist_for_part(self, R_part, p_part):
        """Wrist pose (position, rotation) that places the part origin at p_part with R_part."""
        Rw = R_part @ self.T_wp[:3, :3].T
        return p_part - Rw @ self.T_wp[:3, 3], Rw

    def _solve_near(self, q, p, R):
        """IK from the previous posture. A large joint step, or a failed solve, triggers a search over
        fixed-seed random arm postures; the converged solution closest to q is kept (branch switch)."""
        try:
            cand = self.arm.solve(q, p, R)
            if np.abs(cand[36:43] - q[36:43]).max() <= .12:
                return cand
            first = cand
        except Unreachable as exc:
            first = None
            failure = exc
        lo, hi = self.arm.ranges
        best = None if first is None else (np.abs(first[36:43] - q[36:43]).max(), first)
        for seed in self._seeds:
            s = q.copy()
            s[36:43] = lo + (hi - lo) * seed
            try:
                cand = self.arm.solve(s, p, R)
            except Unreachable:
                continue
            step = np.abs(cand[36:43] - q[36:43]).max()
            if best is None or step < best[0]:
                best = (step, cand)
        if best is None:
            raise failure
        return best[1]

    def _ik_track(self, q, poses, torso=None):
        q = q.copy()
        out = []
        for k, (p, R) in enumerate(poses):
            if torso is not None:
                q[19:22] = torso[k]
            q = self._solve_near(q, p, R)
            out.append(q.copy())
        if len(out) > 1 and np.max(np.abs(np.diff(out, axis=0))) > .28:
            raise Unreachable('discontinuous insert track')
        return out

    def _clearance(self, q, released=None):
        """(part-to-rack, part-to-robot) minimum distance at posture q, metres (hand excluded).

        released: (p, R) world pose of the part once it has left the hand. The part then stays in
        the opening, so its geom is placed there and the robot distance is not defined (None)."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        if released is not None:
            # MuJoCo centres mesh geoms on their centroid: the geom frame is the body frame composed
            # with the stored geom offset. Place the body at the released pose, then compose.
            Rb = released[1]
            Rg = mj_quat_to_mat(self.m.geom_quat[self.part_geom])
            d.geom_xpos[self.part_geom] = released[0] + Rb @ self.m.geom_pos[self.part_geom]
            d.geom_xmat[self.part_geom] = (Rb @ Rg).reshape(9)
        z = np.zeros(6)
        dr = min(mj.mj_geomDistance(self.m, d, self.part_geom, g, PART_QUERY_M, z) for g in self.rack_geoms)
        if released is not None:
            return float(dr), None
        dl = min(mj.mj_geomDistance(self.m, d, self.part_geom, g, PART_QUERY_M, z) for g in self.robot_geoms)
        return float(dr), float(dl)

    def _margin(self, q):
        r = self.arm.ranges
        vals = [np.min(np.minimum(q[36:43] - r[0], r[1] - q[36:43]))]
        for j in range(self.m.njnt):
            adr = self.m.jnt_qposadr[j]
            if 19 <= adr <= 21:
                lo, hi = self.m.jnt_range[j]
                vals.append(min(q[adr] - lo, hi - q[adr]))
        return float(min(vals))

    # ---- planning -----------------------------------------------------------------------
    def plan(self, q_hold, T_wrist_part, candidate, push=None, squeeze=0., raise_order='pitch', stop_insert=False,
             hold_fingers=None, place=False, open_order='thumb_last', lean_wall=False, release_mode='open'):
        """Segment list [(name, seconds, angles, ff)]. Raises Unreachable naming the stage.

        q_hold: 50-vector robot qpos at the end of the source pick. Only joints 7: are used; the
        base is replaced by self.base. T_wrist_part: part pose in the wrist frame (estimate).
        candidate: library grasp with 'T_part_hand', 'open' and 'close' finger postures.
        push: None for the direct insert (to the 6 mm setback), or dict(frac, dy, dz) for the push variant:
        insert to the stop, release, retract, push posture, push to the setback with the wrist offset
        (dy, dz) in the world frame, retract, walk.
        squeeze: extra closure before the raise, as a fraction of (close - open), ramped over SQUEEZE_S.
        raise_order: 'pitch' (wrist pitch back about world y, then translate and roll) or 'slerp'
        (one translate with the shortest-arc rotation to the align orientation).
        """
        if float(candidate['T_part_hand'][0][3]) > 0:
            raise ValueError('gripped end is the +x end; this planner grips the -x end only')
        # place-then-release: insert to the stop, lower to the floor, slow open, settle, then any push
        stop_insert = bool(stop_insert or place)
        self.set_in_hand(T_wrist_part)
        shut = self.closed_posture(candidate)
        opened = self.arm.fingers_q(candidate['open'])
        q0 = np.asarray(q_hold, float).copy()
        q0[:7] = self.base
        q0[-7:] = shut
        if hold_fingers is not None:     # replanning from a measured posture: keep its finger closure
            q0[-7:] = np.asarray(hold_fingers, float)
        torso0 = q0[19:22].copy()
        self.report = dict(slot=self.slot, candidate=candidate.get('id'), failure=None)

        # place mode: the part's -y face rests on the lean wall (-y slot wall), LEAN_GAP_M off it, so the
        # wall catches a lean and the partner side keeps its clearance; the COM is centred by this offset
        y_lean = None
        if place and lean_wall:
            # origin placed so the partner-side clearance (far wall) is PARTNER_TARGET_MM, the part leaning on the
            # lean (-y) wall side; the rule needs >= 29.9 mm
            y_lean = self.slot_xy[1][1] - float(self.hi[2]) - PARTNER_TARGET_MM * 1e-3
        o_align, o_final = self.targets(centre_com=bool(place) and not lean_wall, y_override=y_lean)
        hold = self._part_pose(q0)
        self.report.update(hold_origin=hold[:3, 3].round(4).tolist(), align_origin=o_align.round(4).tolist(),
                           final_origin=o_final.round(4).tolist(),
                           insert_travel_m=round(float(o_final[0] - o_align[0]), 4))
        stages = []  # (name, seconds, qs, weight_profile)
        # 0 squeeze: the fingers close further on the hold, ramped; the arm is still.
        over = shut + float(squeeze) * (shut - opened)
        sq = []
        for u in np.linspace(0., 1., N_SQUEEZE):
            v = u * u * (3 - 2 * u)
            q = q0.copy()
            q[-7:] = shut + (over - shut) * v
            sq.append(q)
        if float(squeeze) != 0.:
            stages.append(('squeeze', SQUEEZE_S, sq, 'full'))
        else:
            sq = [q0]    # no squeeze: the raise starts from the library hold exactly as before
        self.report['squeeze'] = float(squeeze)

        def run(name, fn):
            try:
                return fn()
            except Unreachable as exc:
                self.report['failure'] = '%s: %s' % (name, exc)
                raise

        # 1 raise trim: the reverse of the downward turn. Phase A pitches the wrist back about world y
        # about the wrist (the turn pivot, which keeps the part centre under the pinch). Phase B moves the
        # wrist to the align pose while rolling to ROT_X_90. A joint-space move between the postures
        # rotates the part out of the grasp (measured on the bench).
        pw_al, Rw_al = self._wrist_for_part(ROT_X_90, o_align)
        t_al = torso0 if self.torso_align is None else self.torso_align
        Pw0, Rw0 = self._fk(q0)
        seed = sq[-1]
        if raise_order == 'pitch':
            R_pre, th = _undo_turn(self._part_pose(q0)[:3, :3])
            self.report['raise_pitch_deg'] = round(float(np.degrees(th)), 2)
            Rw_pre = _rot_y_world(-th) @ Rw0
            qa = run('raise trim', lambda: self._ik_track(
                seed, [(Pw0, _rot_y_world(-th * v) @ Rw0) for v in np.linspace(0., 1., N_RAISE_PITCH)]))
            slerp = Slerp([0., 1.], Rotation.from_matrix([Rw_pre, Rw_al]))
            seed = qa[-1]
        elif raise_order == 'slerp':
            qa = []
            slerp = Slerp([0., 1.], Rotation.from_matrix([Rw0, Rw_al]))
        else:
            raise ValueError('raise_order must be pitch or slerp')
        poses, torso_sched = [], []
        for k in range(N_RAISE):
            u = k / (N_RAISE - 1)
            s = u * u * (3 - 2 * u)
            poses.append(((1 - s) * Pw0 + s * pw_al, slerp(s).as_matrix()))
            torso_sched.append((1 - s) * torso0 + s * t_al)
        qb = run('raise trim', lambda: self._ik_track(seed, poses, torso_sched))
        raise_qs = qa + qb
        if np.max(np.abs(np.diff(raise_qs, axis=0))) > .28:
            raise Unreachable('discontinuous raise move')
        self.report['align_branch_step_rad'] = round(float(np.abs(raise_qs[-1][36:43] - q0[36:43]).max()), 4)
        stages.append(('raise trim', RAISE_S, raise_qs, 'full'))
        self.report['raise_order'] = raise_order

        # 2 align at mouth: hold the posture while the estimate is checked.
        stages.append(('align at mouth', ALIGN_S, [raise_qs[-1]] * N_HOLD, 'full'))

        # 3 insert: straight +x move, optional torso sweep (reverse of the withdraw sweep).
        def insert():
            poses = []
            for u in np.linspace(0., 1., N_INSERT):
                p = (1 - u) * o_align + u * o_final
                poses.append(self._wrist_for_part(ROT_X_90, p))
            return poses
        t_end = t_al if self.torso_end is None else self.torso_end
        sched = [t_al + (t_end - t_al) * (k / (N_INSERT - 1)) for k in range(N_INSERT)]
        qi_full = run('insert', lambda: self._ik_track(stages[-1][2][-1], insert(), sched))
        o_stop = o_final
        qi = qi_full
        if push is not None or stop_insert:
            # insert until the hand first comes within PUSH_STOP_M of a rack face (the last clear step is kept)
            # the stop is judged with the fingers open: release opens the hand at the stop
            hc = []
            for q in qi_full:
                qo = q.copy()
                qo[-7:] = opened
                hc.append(self._hand_rack(qo))
            k = next((i for i, h in enumerate(hc) if h < PUSH_STOP_M), len(hc))
            if k == 0:
                raise Unreachable('hand within stop clearance at the align posture')
            qi = qi_full[:k]
            u_stop = (k - 1) / (N_INSERT - 1)
            o_stop = (1 - u_stop) * o_align + u_stop * o_final
            self.report['stop_origin_x'] = round(float(o_stop[0]), 4)
        stages.append(('insert', INSERT_S * len(qi) / N_INSERT, qi, 'full'))
        self.report['stop_hover'] = self._support(o_stop)

        base_q = qi[-1]
        if place:
            # 3b lower to contact: descend at the stop x and y until the bottom reaches the floor backstop
            # (floor + bbox half-height). The bench stops this segment early on the policy's own load signal.
            z_floor_c = self.floor_z + float(self.hi[1])
            lp = []
            for z in np.linspace(o_stop[2], z_floor_c, N_LOWER):
                lp.append(self._wrist_for_part(ROT_X_90, np.array([o_stop[0], o_stop[1], z])))
            qlow = run('lower', lambda: self._ik_track(qi[-1], lp))
            stages.append(('lower', LOWER_S, qlow, 'full'))
            base_q = qlow[-1]
            o_stop = np.array([o_stop[0], o_stop[1], z_floor_c])
            o_final = np.array([o_final[0], o_final[1], z_floor_c])   # the setback is reached on the floor
            self.report['stop_contact'] = self._support(o_stop)

        # 4 release: fingers open at the stop posture; the arm is still.
        rel = []
        fing_now = base_q[-7:].copy()     # release opens from the posture actually held (squeezed)
        limp = bool(place and release_mode == 'limp')
        if limp:
            # limp release: fingers keep their posture (the bench ramps their gains to zero: passive), the wrist
            # is still for LIMP_HOLD_S, then the hand withdraws at LIMP_SPEED_M_S over LIMP_BACK_M
            if release_mode not in ('open', 'limp'):
                raise ValueError('release_mode must be open or limp')
            lq = []
            for u in np.linspace(0., 1., N_HOLD):
                q = base_q.copy()
                q[-7:] = fing_now
                lq.append(q)
            stages.append(('limp', LIMP_RAMP_S, lq, 'release'))
            stages.append(('hold', LIMP_HOLD_S, [base_q.copy() for _ in range(N_HOLD)], 'release'))
            rel = [base_q.copy()]
        elif place:
            # slow open over RELEASE_OPEN_S: index and middle first (u .0-.6), thumb last (u .5-1)
            # open_order 'simultaneous' opens all fingers together over the same span (comparison variant)
            if open_order not in ('thumb_last', 'simultaneous', 'index_last'):
                raise ValueError('open_order must be thumb_last, simultaneous or index_last')
            for u in np.linspace(0., 1., N_RELEASE):
                if open_order == 'thumb_last':
                    uf = np.array([min(1., max(0., (u - .5) / .5))] * 3 + [min(1., u / .6)] * 4)
                elif open_order == 'index_last':   # thumb first (u 0-.5), middle (.2-.6), index last (.5-1)
                    thumb = min(1., u / .5)
                    middle = min(1., max(0., (u - .2) / .4))
                    index = min(1., max(0., (u - .5) / .5))
                    uf = np.array([thumb] * 3 + [middle] * 2 + [index] * 2)
                else:
                    uf = np.full(7, u)
                q = base_q.copy()
                q[-7:] = fing_now + (opened - fing_now) * uf
                rel.append(q)
            stages.append(('release', RELEASE_OPEN_S, rel, 'release'))
            stages.append(('settle', SETTLE_S, [rel[-1]] * N_HOLD, 'free'))
        elif not limp:
            for u in np.linspace(0., 1., N_HOLD):
                q = base_q.copy()
                q[-7:] = fing_now + (opened - fing_now) * u
                rel.append(q)
            stages.append(('release', RELEASE_S, rel, 'release'))

        # 5 retract: hand back -x, fingers open, no part load.
        p_end, R_end = self._wrist_for_part(ROT_X_90, o_stop)
        # a stopped insert leaves the hand near the mouth: back off the short distance (reach)
        back = LIMP_BACK_M if limp else (PUSH_BACK_M if (push is not None or stop_insert) else RETRACT_M)
        def retract():
            return [(p_end + np.array([-back * u, 0., 0.]), R_end) for u in np.linspace(0., 1., N_MOVE)]
        # the torso completes its sweep to the end posture during the retract (the stop may be earlier)
        ts = base_q[19:22].copy()
        torso_r = [ts + (t_end - ts) * u for u in np.linspace(0., 1., N_MOVE)]
        qr = run('retract', lambda: self._ik_track(rel[-1], retract(), torso_r))
        for q in qr:
            q[-7:] = fing_now if limp else opened     # limp: the fingers stay passive, they are not opened
        stages.append(('retract', LIMP_BACK_M / LIMP_SPEED_M_S if limp else (RETRACT_S if push is None else RETRACT_S * .5),
                       qr, 'free'))
        # part origin per posture, for stages after release. Limp: the fingers stay on the part by design, so the
        # released-part check is not applied to the withdraw (the rack and hand-rack checks still are)
        pose_of = {} if limp else {'retract': [o_stop] * len(qr)}
        if place:
            pose_of['settle'] = [o_stop] * N_HOLD
        last = qr

        if push is not None:
            frac, dy, dz = float(push['frac']), float(push['dy']), float(push['dz'])
            if not 0 < frac <= 1:
                raise ValueError('push finger fraction must be in (0, 1]')
            fing = opened + (shut - opened) * frac
            # 6 push posture: close the hand to the push shape at the retracted wrist pose.
            pp = []
            for u in np.linspace(0., 1., N_HOLD):
                q = qr[-1].copy()
                q[-7:] = opened + (fing - opened) * u
                pp.append(q)
            stages.append(('push posture', RELEASE_S, pp, 'free'))
            pose_of['push posture'] = [o_stop] * len(pp)
            # 7 push: the wrist moves from the retracted pose to the setback target, offset (dy, dz).
            o_back = o_stop - np.array([back, 0., 0.])
            o_path = [(1 - u) * o_back + u * o_final for u in np.linspace(0., 1., N_PUSH)]
            def push_track():
                poses = []
                for o in o_path:
                    w, R = self._wrist_for_part(ROT_X_90, o)
                    poses.append((w + np.array([0., dy, dz]), R))
                return poses
            qp = run('push', lambda: self._ik_track(pp[-1], push_track()))
            for q in qp:
                q[-7:] = fing
            # contact model: the leading hand geom (palm or fingers) pushes the part's gripped (-x) end face. The
            # part stays at the stop until a hand geom reaches it, then moves with the hand (smallest x that is not
            # penetrated), never behind the stop. The wrist-target origin is not used.
            px = [self._palm_origin(q, o_stop) for q in qp]
            # the push ends when the part reaches the setback (the hand is not driven further)
            reach = [x >= o_final[0] - PUSH_REACH_TOL_M for x in px]
            if not any(reach):
                self.report['push_reach_mm'] = round(1000 * float(px[-1] - o_final[0]), 2)
                self.report['failure'] = 'push short of the setback'
                raise Unreachable('push: part reaches x=%.3f, setback %.3f' % (px[-1], o_final[0]))
            kf = reach.index(True)
            qp, px = qp[:kf + 1], px[:kf + 1]
            stages.append(('push', PUSH_S * len(qp) / N_PUSH, qp, 'free'))
            pose_of['push'] = [np.array([x, o_stop[1], o_stop[2]]) for x in px]
            self.report['push_reach_mm'] = round(1000 * float(px[-1] - o_final[0]), 2)
            # 8 retract after the push, fingers open
            p_pe, R_pe = self._fk(qp[-1])
            def retract2():
                return [(p_pe + np.array([-PUSH_BACK_M * u, 0., 0.]), R_pe) for u in np.linspace(0., 1., N_MOVE)]
            qr2 = run('retract after push', lambda: self._ik_track(qp[-1], retract2()))
            for i, q in enumerate(qr2):
                v = min(1., i / max(1, N_HOLD - 1))      # ramp the fingers from the push posture to open
                q[-7:] = fing + (opened - fing) * v
            stages.append(('retract after push', RETRACT_S, qr2, 'free'))
            pose_of['retract after push'] = [pose_of['push'][-1]] * len(qr2)
            last = qr2

        # walk posture: wrist to a side-hanging pose, orientation kept.
        # the walk drop is the largest of WALK_DROPS_M that the arm can reach from the last posture
        p_now, R_now = self._fk(last[-1])
        qw, drop_used = None, None
        for drop in WALK_DROPS_M:
            goal = p_now + np.array([0., 0., -drop])
            try:
                qw = self._ik_track(last[-1], [(p_now + (goal - p_now) * u, R_now) for u in np.linspace(0., 1., N_MOVE)])
                drop_used = drop
                break
            except Unreachable:
                continue
        if qw is None:
            self.report['failure'] = 'walk posture: no reachable drop'
            raise Unreachable('walk posture: no reachable drop')
        self.report['walk_drop_m'] = drop_used
        for q in qw:
            q[-7:] = opened
        stages.append(('walk posture', WALK_S, qw, 'free'))
        # the part's pose at the walk: where the last push left it, else where the release left it (the stop)
        walk_part = pose_of['retract after push'][-1] if push is not None else o_stop
        pose_of['walk posture'] = [walk_part] * len(qw)

        # per-segment plan-time clearances (part pose as the planner sees it at each step)
        out, rows = [], []
        for name, seconds, qs, profile in stages:
            if profile == 'free':
                weights = [0.] * len(qs)
            elif profile == 'release':
                weights = list(self.mass * np.linspace(1., 0., len(qs)))
            else:
                weights = [self.mass] * len(qs)
            points = [self._part_pose(q)[:3, 3] + self._part_pose(q)[:3, :3] @ self.com
                      if w > 0 else None for q, w in zip(qs, weights)]
            try:
                angles, ff = self.arm.bank(np.asarray(qs), weights, points)
            except Unreachable as exc:
                self.report['failure'] = '%s: %s' % (name, exc)
                raise
            out.append((name, seconds, angles, ff))
            origins = pose_of.get(name)
            rows.append(self._stage_row(name, qs, ff, profile,
                                        released=None if origins is None else [(o, ROT_X_90) for o in origins]))
            if rows[-1].get('hand_part_min_mm') is not None and rows[-1]['hand_part_min_mm'] < 0 \
                    and name != 'push':
                self.report['failure'] = '%s: hand-part penetration %.2f mm' % (name, rows[-1]['hand_part_min_mm'])
                raise Unreachable('%s: hand penetrates the released part by %.2f mm' % (name, -rows[-1]['hand_part_min_mm']))
        self.report['stages'] = rows
        if min(r['clear_rack_min_mm'] for r in rows) < 0:
            self.report['failure'] = 'part-rack penetration'
            raise Unreachable('part-rack penetration along the plan')
        if min(r['hand_rack_min_mm'] for r in rows) < 0:
            self.report['failure'] = 'hand-rack penetration'
            raise Unreachable('hand-rack penetration along the plan')
        self.report['qpath'] = [np.asarray(q).tolist() for _, _, qs, _ in stages for q in qs]
        self.report['margin_min_rad'] = round(min(r['margin_min_rad'] for r in rows), 4)
        self.report['clear_rack_min_mm'] = min(r['clear_rack_min_mm'] for r in rows)
        self.report['hand_rack_min_mm'] = min(r['hand_rack_min_mm'] for r in rows)
        # offsets are judged on the stages the offset affects (insert to the stop, release, retract, push)
        self.report['push_hand_min_mm'] = min(r['hand_rack_min_mm'] for r in rows
                                              if r['stage'] in ('insert', 'release', 'retract', 'push posture', 'push'))
        self.report['clear_robot_min_mm'] = min(r['clear_robot_min_mm'] for r in rows if r['clear_robot_min_mm'] is not None)
        self.report['torque_ratio_max'] = round(max(r['torque_ratio_max'] for r in rows), 3)
        self.report['torso_align'] = t_al.round(4).tolist()
        self.report['torso_end'] = t_end.round(4).tolist()
        self.report['push'] = push
        self.report['stop_support'] = dict(hover=self.report.get('stop_hover'), contact=self.report.get('stop_contact'))
        return out

    def _support(self, o):
        """Stop report at part origin o: COM past the mouth edge (mm, + inside the mouth), bottom gap to the slot
        floor (mm), and the fraction of the footprint over the floor when the bottom is on the floor."""
        com_w = o + ROT_X_90 @ self.com
        bottom = float(o[2] + self.lo[1])                 # bottom face (CAD y-min maps to world z-min)
        gap = bottom - self.floor_z
        out = dict(com_inside_mm=round(1e3 * float(com_w[0] - self.mouth_x), 2),
                   com_y_m=round(float(com_w[1]), 4), com_z_m=round(float(com_w[2]), 4),
                   bottom_gap_mm=round(1e3 * gap, 2), origin=np.round(o, 4).tolist())
        if abs(gap) <= SUPPORT_TOL_MM * 1e-3:
            fx = (float(o[0] + self.lo[0]), float(o[0] + self.hi[0]))
            fy = (float(o[1] - self.hi[2]), float(o[1] + self.hi[2]))     # CAD z maps to world -y
            ox = max(0., min(fx[1], self.slot_xy[0][1]) - max(fx[0], self.slot_xy[0][0])) / (fx[1] - fx[0])
            oy = max(0., min(fy[1], self.slot_xy[1][1]) - max(fy[0], self.slot_xy[1][0])) / (fy[1] - fy[0])
            out['floor_support_frac'] = round(float(ox * oy), 3)
        else:
            out['floor_support_frac'] = 0.
        out['com_short'] = bool(out['com_inside_mm'] < 30.)
        return out

    def plan_push_search(self, q_hold, T_wrist_part, candidate, *, frac=PUSH_FRAC, dys=(-.02, -.01, 0., .01, .02),
                         dzs=(-.02, 0., .02), squeeze=0., raise_order='pitch', hold_fingers=None):
        """Push-variant plan with the wrist push offset (dy, dz) chosen by grid search.

        The offset that keeps the largest hand-to-rack clearance over the stop, release, retract and push
        segments is chosen among the feasible plans. Returns (segments, report, grid) where grid lists every tried offset."""
        best, grid = None, []
        for dy in dys:
            for dz in dzs:
                try:
                    segs = self.plan(q_hold, T_wrist_part, candidate, push=dict(frac=frac, dy=dy, dz=dz),
                                     squeeze=squeeze, raise_order=raise_order, hold_fingers=hold_fingers)
                except Unreachable as exc:
                    grid.append(dict(dy=dy, dz=dz, failure=str(exc)))
                    continue
                r = dict(self.report)
                grid.append(dict(dy=dy, dz=dz, hand_rack_min_mm=r['hand_rack_min_mm'], clear_rack_min_mm=r['clear_rack_min_mm']))
                if r['hand_rack_min_mm'] < PUSH_CLEAR_MIN_MM:
                    grid[-1]['failure'] = 'hand clearance below %.1f mm' % PUSH_CLEAR_MIN_MM
                    continue
                key = (r['push_hand_min_mm'], -abs(dy), -abs(dz))
                if best is None or key > best[0]:
                    best = (key, segs, r)
        if best is None:
            raise Unreachable('no push offset is feasible')
        self.report = best[2]
        return best[1], best[2], grid

    def closed_posture(self, candidate):
        """Finger posture commanded while holding: the library close posture (the Pick command)."""
        return self.arm.fingers_q(candidate['close'])

    def targets(self, centre_com=False, y_override=None):
        """Part-origin targets (origin = CAD bounding-box centre) for align and for the end of the insert.
        The gripped (-x) end finishes SETBACK_M inside the mouth, as the source placement does
        (S13 origin x = 0.2318 = SETBACK_M - lo_x)."""
        # centre_com: the origin is offset so the COM (world y = -CAD z) sits on the slot centre line; the
        # part then stands on its base with no lateral offset (the settle study parts are laterally centred)
        y = float(y_override) if y_override is not None else self.y_c + (float(self.com[2]) if centre_com else 0.)
        o_align = np.array([self.mouth_x - FRONT_OFF_M - self.hi[0], y, self.z_c])
        o_final = np.array([self.mouth_x + SETBACK_M - self.lo[0], y, self.z_c])
        return o_align, o_final

    def _hand_rack(self, q):
        """Minimum distance (m, capped at PART_QUERY_M) from the hand geoms to the rack geoms at posture q."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        z = np.zeros(6)
        return min(mj.mj_geomDistance(self.m, d, g, r, PART_QUERY_M, z)
                   for g in self.hand_geoms for r in self.rack_geoms)

    def _part_dist(self, q, pose, geoms):
        """Minimum distance (m) from the part geom (at world pose (p, R)) to geoms at posture q."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        p, Rb = pose[0], pose[1]
        Rg = mj_quat_to_mat(self.m.geom_quat[self.part_geom])
        d.geom_xpos[self.part_geom] = p + Rb @ self.m.geom_pos[self.part_geom]
        d.geom_xmat[self.part_geom] = (Rb @ Rg).reshape(9)
        z = np.zeros(6)
        return min(mj.mj_geomDistance(self.m, d, self.part_geom, g, PART_QUERY_M, z) for g in geoms)

    def _palm_origin(self, q, o_stop):
        """Part origin during the push at posture q: o_stop until the leading hand geom (palm or finger)
        touches the part, then the smallest x that no hand geom penetrates (bisection)."""
        def pen(x):
            return self._part_dist(q, (np.array([x, o_stop[1], o_stop[2]]), ROT_X_90), self.hand_geoms)
        if pen(o_stop[0]) >= 0:
            return float(o_stop[0])
        lo, hi = float(o_stop[0]), float(o_stop[0]) + PUSH_MAX_M
        if pen(hi) < 0:
            raise Unreachable('palm would penetrate the part beyond %.2f m' % PUSH_MAX_M)
        for _ in range(30):
            mid = .5 * (lo + hi)
            if pen(mid) < 0:
                lo = mid
            else:
                hi = mid
        return hi

    def _hand_part(self, q, released):
        """Minimum hand-geom to part distance (m) at posture q, with the part at the released pose."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        Rb = released[1]
        Rg = mj_quat_to_mat(self.m.geom_quat[self.part_geom])
        d.geom_xpos[self.part_geom] = released[0] + Rb @ self.m.geom_pos[self.part_geom]
        d.geom_xmat[self.part_geom] = (Rb @ Rg).reshape(9)
        z = np.zeros(6)
        return min(mj.mj_geomDistance(self.m, d, self.part_geom, g, PART_QUERY_M, z) for g in self.hand_geoms)

    def _stage_row(self, name, qs, ff, profile, released=None):
        """released: None while the part is in the hand, else a list of (p, R) part poses, one per posture."""
        cr, cl, ch, hp = [], [], [], []
        for i, q in enumerate(qs):
            rel = None if released is None else released[i]
            dr, dl = self._clearance(q, rel)
            cr.append(dr)
            if dl is not None:
                cl.append(dl)
            ch.append(self._hand_rack(q))
            if rel is not None:
                hp.append(self._hand_part(q, rel))
        ratio = float(np.max(np.abs(ff) / self.arm.limit))
        return dict(stage=name, n=len(qs), margin_min_rad=round(min(self._margin(q) for q in qs), 4),
                    clear_rack_min_mm=round(1000 * min(cr), 2),
                    clear_robot_min_mm=round(1000 * min(cl), 2) if cl else None,
                    hand_rack_min_mm=round(1000 * min(ch), 2),
                    hand_part_min_mm=round(1000 * min(hp), 2) if hp else None,
                    torque_ratio_max=round(ratio, 3))


def plan_insert(root, dest_slot, q_hold, T_wrist_part, candidate, *, base, torso_end=None, **kw):
    """Segment list for one insertion. Keyword options are those of InsertPlanner."""
    return InsertPlanner(root, dest_slot, base, torso_end=torso_end, **kw).plan(q_hold, T_wrist_part, candidate)
