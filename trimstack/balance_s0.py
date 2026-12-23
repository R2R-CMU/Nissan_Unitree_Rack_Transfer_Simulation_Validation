"""S0 balance bench driver (registration S0 v1, amendments S0-1 and S0-2). Bench only, not wired into the engine.

Chain postures from gs_x40_dz20.npz: the chain arm is the RIGHT arm (planner qpos 36:43, sensed 29..35) and follows
path_arm[ROW_KNOT_24, k] for every knot k = 24..83 (path index = knot number). The waist is the chain ramp
  fa = min(t_of[k] / T_RAMP, 1); waist = (-0.28 + 0.43 fa, -0.06 - 0.14 fa, -0.08).
Right fingers hold the closed posture of the candidate (planner.closed_posture), so the grip keeps its preload.
Legs and the left arm stay at the recorded hold posture (left arm = the hold_off carry configuration, S0-2 item 4).

Sensed joint order (43): legs 0..11, waist yaw/roll/pitch 12..14, left arm 15..21, left hand 22..28,
right arm 29..35, right hand 36..42.
"""
import numpy as np
import mujoco as mj

WAIST_IDX = slice(12, 15)
RIGHT_ARM_IDX = slice(29, 36)
RIGHT_HAND_IDX = slice(36, 43)
LEFT_ARM_IDX = slice(15, 22)
LEFT_HAND_IDX = slice(22, 29)
# S0-2 item 4: the hold posture's left thumb touches the left hip (-0.12 mm at step 0 of the hold), so the fold of the
# option (trimstack/left_fold.py: SONIC HOME left arm, thumb fold, other left fingers 0) is used in every posture.
LEFT_FOLD_ARM = np.array([0.2, 0.2, 0.0, 0.6, 0.0, 0.0, 0.0])
LEFT_FOLD_HAND = np.array([0.0, 1.047, 1.745, 0.0, 0.0, 0.0, 0.0])
PENETRATION_LIMIT_M = 0.001            # any contact deeper than 1 mm inside the path or a posture raises
ROW_KNOT_24 = 51                       # row of gs_x40_dz20.npz whose knot is 24 (checked in load_chain)
KNOTS = list(range(24, 84))            # knot 24 (b) to knot 83 (c)
MOVE_S, HOLD_S = 3.0, 5.0              # s per knot-group move, s per hold
HOLD_TO_24_S = 6.0                     # slow joint path from the hold to knot 24 (collision-checked)
RACK_ABORT_M = 0.200                   # no-rack variant: abort below this distance (S0-2 item 1)
DZ = 0.020


def dz_of(k):
    """Raise profile of the chain (chainsave / yaw9): 0 at knots 0..8, ramps to DZ at 16, back to 0 at 64."""
    if k <= 8: return 0.0
    if k < 16: return DZ * (k - 8) / 8
    if k <= 48: return DZ
    if k < 64: return DZ * (64 - k) / 16
    return 0.0


def waist_ramp(t, t_ramp):
    """Chain waist at time t along the ramp: (yaw, roll, pitch)."""
    fa = min(float(t) / float(t_ramp), 1.0)
    return np.array([-0.28 + 0.43 * fa, -0.06 - 0.14 * fa, -0.08])


def load_chain(gs_path, t_of, t_ramp):
    """(arm, waist) dicts over KNOTS. arm[k] = path_arm[ROW_KNOT_24, k] (right arm); waist[k] = ramp at t_of[k].
    Checks: the row is knot 24, path sample 24 equals the row's arm, the path is finite on KNOTS."""
    z = np.load(gs_path)
    assert int(np.asarray(z['knot'])[ROW_KNOT_24]) == 24, 'ROW_KNOT_24 is not knot 24'
    path = np.asarray(z['path_arm'][ROW_KNOT_24], float)
    assert np.allclose(path[24], np.asarray(z['arm'][ROW_KNOT_24], float)), 'path sample 24 != arm of the row'
    arm = {k: path[k].copy() for k in KNOTS}
    assert all(np.all(np.isfinite(arm[k])) for k in KNOTS), 'path_arm not finite on knots 24..83'
    waist = {k: waist_ramp(t_of[k], t_ramp) for k in KNOTS}
    return arm, waist


def closed_hand_sensed(planner, closed_by_name):
    """Right-hand closed posture in SENSED order (sensed 36..42), mapped by joint NAME.

    closed_by_name: dict joint name -> value, as the planner's fingers_q gives it (its own name list). The sensed index
    of each joint is its qpos address minus 7 (the qpos of the free base), not its position in any list."""
    m = planner.m
    out = np.zeros(7)
    for name, val in closed_by_name.items():
        if not name.startswith('right_hand'):
            continue
        s = int(m.jnt_qposadr[m.joint(name).id]) - 7
        assert 36 <= s <= 42, 'right hand joint %s maps to sensed %d' % (name, s)
        out[s - 36] = float(val)
    assert np.count_nonzero(out) >= 1, 'no right hand joints in the closed posture'
    return out


def sensed43(q_hold50_or_43):
    """The sensed 43-vector. Accepts only a length-43 vector or a 50-vector (qpos: base 7 + 43), never anything else."""
    q = np.asarray(q_hold50_or_43, float).ravel()
    if q.size == 50:
        q = q[7:50]
    assert q.size == 43, 'q_hold must be the sensed 43-vector (or a 50-vector qpos), got %d' % q.size
    return q.copy()


def posture_q(q_hold43, arm7, waist3, closed_hand7):
    """Sensed 43-vector: hold posture with the chain arm, the waist and the closed right hand set."""
    q = sensed43(q_hold43)
    q[WAIST_IDX] = waist3
    q[LEFT_ARM_IDX] = LEFT_FOLD_ARM
    q[LEFT_HAND_IDX] = LEFT_FOLD_HAND
    q[RIGHT_ARM_IDX] = arm7
    q[RIGHT_HAND_IDX] = closed_hand7
    return q


def static_ff(model, q50, order, part_w_motor=None):
    """Static feedforward in motor order: qfrc_bias (gravity and Coriolis at zero velocity, no contact forces), legs
    zero (SONIC owns them), plus the part weight on the arm (planner._part_weight_torque, CAD mass, motor order)."""
    d = mj.MjData(model)
    d.qpos[:50] = q50
    d.qvel[:] = 0.
    mj.mj_forward(model, d)
    tau = np.asarray(d.qfrc_bias[6:49], float).copy()      # sensed order
    tau[:12] = 0.                                          # legs: sensed indices 0..11
    tau_m = tau[order]                                     # motor order
    if part_w_motor is not None:
        tau_m = tau_m + np.asarray(part_w_motor, float)    # planner part weight is already in motor order
    return tau_m


def path_contacts(model, q50, floor_geom_names=('floor',)):
    """Non-floor contacts at posture q50 (mj_forward, no physics): list of (body1, body2, dist_m)."""
    d = mj.MjData(model)
    d.qpos[:model.nq] = np.zeros(model.nq)
    d.qpos[:50] = q50
    mj.mj_forward(model, d)
    out = []
    for i in range(d.ncon):
        c = d.contact[i]
        n1 = model.geom(c.geom1).name or ''
        n2 = model.geom(c.geom2).name or ''
        if n1 in floor_geom_names or n2 in floor_geom_names:
            continue
        out.append((model.body(model.geom_bodyid[c.geom1]).name, model.body(model.geom_bodyid[c.geom2]).name, float(c.dist)))
    return out


def deep_contacts(model, q50):
    """Contacts (non-floor) deeper than PENETRATION_LIMIT_M at posture q50."""
    return [c for c in path_contacts(model, q50) if c[2] < -PENETRATION_LIMIT_M]


def build_segments(planner, model, q_hold43, arm, waist, closed_hand7, base7):
    """Segments (name, seconds, angles, ff) in motor order.
    1. hold -> knot 24 (b): joint interpolation over HOLD_TO_24_S, every row checked for non-floor contacts (raise).
    2. hold 5 s at knot 24.
    3. every knot 24..83 in turn: MOVE_S per group of 6 knots, the path interpolated through every knot; the group
       rows are commanded (no skipped knots).
    4. hold 5 s at knot 83 (c)."""
    order = planner.arm.order

    def q_at(k):
        return posture_q(q_hold43, arm[k], waist[k], closed_hand7)

    def row(q43):
        q50 = np.concatenate([np.asarray(base7, float), q43])
        ff = static_ff(model, q50, order, _part_w(planner, q50))
        return q43[order], ff

    segs = []
    q_hold = sensed43(q_hold43)
    q_hold[RIGHT_HAND_IDX] = closed_hand7        # H1: keep the grip preload from the first row
    q24 = q_at(24)
    n_steps = int(round(HOLD_TO_24_S / 0.1))
    path = []
    for j in range(n_steps + 1):
        s = j / n_steps
        s = s * s * (3 - 2 * s)                            # smoothstep, as the bench's own interpolation
        q = q_hold + s * (q24 - q_hold)
        bad = deep_contacts(model, np.concatenate([np.asarray(base7, float), q]))
        if bad:
            raise RuntimeError('hold->knot 24 path touches at step %d: %s' % (j, bad[:3]))
        path.append(row(q))
    segs.append(('hold to knot 24 (b)', HOLD_TO_24_S, np.array([p[0] for p in path]), np.array([p[1] for p in path])))
    a, f = row(q24)
    segs.append(('hold knot 24 (b)', HOLD_S, np.vstack([a, a]), np.vstack([f, f])))
    for lo in range(24, 83, 6):
        hi = min(lo + 6, 83)
        rows = [row(q_at(k)) for k in range(lo, hi + 1)]
        segs.append(('knots %d-%d' % (lo, hi), MOVE_S * (hi - lo) / 6.0,
                     np.array([r[0] for r in rows]), np.array([r[1] for r in rows])))
    a, f = row(q_at(83))
    segs.append(('hold knot 83 (c)', HOLD_S, np.vstack([a, a]), np.vstack([f, f])))
    return segs


def _part_w(planner, q50):
    return planner._part_weight_torque(q50)


def robot_rack_min(planner, q50, distmax=0.5):
    """Minimum signed distance (m) between robot geoms (body and hands) and the rack geoms at posture q50.
    Negative values are penetration and are kept (no clipping at zero)."""
    d = planner.arm.d
    d.qpos[:] = q50
    mj.mj_kinematics(planner.m, d)
    best = float(distmax)
    rack = np.asarray(planner.rack_geoms, dtype=int)
    robot = list(planner.robot_geoms) + list(planner.hand_geoms)
    for g in robot:
        for r in rack:
            ft = np.zeros(6)
            dist = mj.mj_geomDistance(planner.m, d, int(g), int(r), best, ft)
            if dist < best:
                best = float(dist)
    return best


def check_no_rack(planner, base7, q43_list, abort_m=RACK_ABORT_M):
    """No-rack variant (S0-2 item 1): minimum distances to the placed rack over all commanded postures, before physics.

    Robot: body and hand geoms, signed. Part: the planner's own part pose (FK x T_wp) and its convex pieces against the
    rack, via _pieces_dist with the full distance cap (not the 50 mm query cap). Raises RuntimeError below abort_m.
    Returns (min robot-to-rack, min part-to-rack) in metres."""
    min_robot, min_part = np.inf, np.inf
    for q43 in q43_list:
        q50 = np.concatenate([np.asarray(base7, float), np.asarray(q43, float)])
        min_robot = min(min_robot, robot_rack_min(planner, q50))
        pose = planner._part_pose(q50)
        dp = planner._pieces_dist(planner.arm.d, planner.rack_geoms, 0.5, (pose[:3, 3], pose[:3, :3]))[0]
        min_part = min(min_part, float(dp))
    if min(min_robot, min_part) < abort_m:
        raise RuntimeError('S0 no-rack abort: robot %.1f mm, part %.1f mm to the rack (limit %.0f mm)'
                           % (min_robot * 1e3, min_part * 1e3, abort_m * 1e3))
    return float(min_robot), float(min_part)


# ---------------------------------------------------------------- heading hold (S0-3)
# Copied from the dock-steps module (source path in the local notes) (offset_hold, YAW_GAIN, YAW_CLIP). Policy inputs only:
# yaw is the IMU heading, never truth. Equivalence to dock_steps is to be confirmed by agent a50d36ce9380c0ba7.
OFFSET_POS_RAD = np.radians(5.5)      # err > 0 (too far left): reference = goal - 5.5 deg
OFFSET_NEG_RAD = np.radians(1.0)      # err < 0 (too far right): reference = goal + 1.0 deg
YAW_GAIN = 1.2                        # rad/s per rad
YAW_CLIP = 0.32                       # rad/s


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def offset_hold_reference(yaw_imu, yaw_goal):
    """Reference heading of the offset hold: goal - 5.5 deg when the error (imu - goal) is positive, goal + 1 deg when
    it is negative. Error zero: the goal + 1 deg branch (the dock_steps rule, which uses err > 0 for the first branch)."""
    err = wrap(float(yaw_imu) - float(yaw_goal))
    return float(yaw_goal) - OFFSET_POS_RAD if err > 0 else float(yaw_goal) + OFFSET_NEG_RAD


class OffsetHold:
    """Latched offset hold: the reference is chosen once, at hold entry, from the IMU yaw error, then held (as
    dock_steps.py does). Call update(yaw_imu) every tick; returns the wz command."""

    def __init__(self, yaw_goal):
        self.yaw_goal = float(yaw_goal)
        self.ref = None

    def update(self, yaw_imu):
        if self.ref is None:
            self.ref = offset_hold_reference(yaw_imu, self.yaw_goal)
        return offset_hold_wz(yaw_imu, self.ref)


def offset_hold_wz(yaw_imu, yaw_ref):
    """Yaw-rate command that holds the imu heading at the reference (clipped). Positive error gives a negative command."""
    return float(np.clip(-YAW_GAIN * wrap(float(yaw_imu) - float(yaw_ref)), -YAW_CLIP, YAW_CLIP))


# ---------------------------------------------------------------- read-only recorder (S0-2)
class Recorder:
    """Per-tick log through mujoco.set_mjcb_control. Reads only: no mj_forward, no writes to the data, no ctrl changes.
    bind(bench) attaches it to the bench's own model and data; other models or data are ignored.
    Rows: time, torso z, pelvis xyz and quaternion, pelvis yaw, joints43 (sensed), commanded posture43 (sensed order,
    NaN before the first planned tick), torque43 (ctrl, motor order), wrist xyz+quat, part xyz+quat, foot yaw L/R,
    then the left and right ankle body positions (xyz each; columns 155:158 and 158:161)."""

    def __init__(self, wrist_body='right_wrist_yaw_link', part_body='part_S15', torso_body='torso_link',
                 foot_bodies=('left_ankle_roll_link', 'right_ankle_roll_link')):
        self.names = (wrist_body, part_body, torso_body, tuple(foot_bodies))
        self.m = None
        self.d = None
        self.bench = None
        self.rows = []
        self.contacts = []

    def bind(self, bench):
        self.bench = bench
        self.m, self.d = bench.m, bench.d
        self.wrist = self.m.body(self.names[0]).id
        self.part = self.m.body(self.names[1]).id
        self.torso = self.m.body(self.names[2]).id
        self.feet = [self.m.body(b).id for b in self.names[3]]

    def __call__(self, model, data):
        if self.m is None or model is not self.m or data is not self.d:     # H3: other models / data are ignored
            return
        t = float(data.time)
        planned = np.full(43, np.nan)
        if self.bench is not None and getattr(self.bench, 'last_planned', None) is not None:
            lp = np.asarray(self.bench.last_planned, float)[:43]
            planned[np.asarray(self.bench.order, int)] = lp            # motor order -> sensed order
        torso_z = float(data.xpos[self.torso][2])
        q = np.asarray(data.qpos, float)
        xw, xq = np.asarray(data.xpos[self.wrist], float), np.asarray(data.xquat[self.wrist], float)
        xp, xpq = np.asarray(data.xpos[self.part], float), np.asarray(data.xquat[self.part], float)
        pelvis_q = q[3:7]
        yaw = float(np.arctan2(2 * (pelvis_q[0] * pelvis_q[3] + pelvis_q[1] * pelvis_q[2]),
                               1 - 2 * (pelvis_q[2] ** 2 + pelvis_q[3] ** 2)))
        feet_yaw = []
        for fb in self.feet:
            fq = np.asarray(data.xquat[fb], float)
            feet_yaw.append(float(np.arctan2(2 * (fq[0] * fq[3] + fq[1] * fq[2]), 1 - 2 * (fq[2] ** 2 + fq[3] ** 2))))
        self.rows.append(np.concatenate([[t, torso_z], q[0:3], pelvis_q, [yaw], q[7:50], planned,
                                         np.asarray(data.ctrl, float)[:43], xw, xq, xp, xpq, feet_yaw,
                                         np.asarray(data.xpos[self.feet[0]], float), np.asarray(data.xpos[self.feet[1]], float)]))
        part_c = 0
        robot_c = []
        for i in range(data.ncon):
            c = data.contact[i]
            n1 = model.geom(c.geom1).name or ''
            n2 = model.geom(c.geom2).name or ''
            b1 = model.body(model.geom_bodyid[c.geom1]).name
            b2 = model.body(model.geom_bodyid[c.geom2]).name
            if n1.startswith('floor') or n2.startswith('floor') or 'floor' in (b1 + b2):
                continue
            if c.dist > 0:
                continue
            if b1 == 'part_S15' or b2 == 'part_S15':
                part_c += 1
            elif b1.startswith('part') or b2.startswith('part'):
                continue                                       # other stock parts: not the robot, not the carried part
            else:
                robot_c.append((b1, b2))
        self.contacts.append((t, part_c, len(robot_c)))

    def save(self, path, order=None):
        # columns: t, torso (pelvis) z, pelvis xyz, pelvis quaternion, pelvis yaw, joints43 (sensed), ctrl_torque_motor43,
        # wrist xyz+quat, part xyz+quat, foot yaw L/R.  order: motor index -> sensed index (for ctrl).
        np.savez(path, rows=np.asarray(self.rows), contacts=np.asarray(self.contacts),
                 order=np.asarray([] if order is None else order, int))


# ---------------------------------------------------------------- start state transform (S0-4 / coordinator decision a)
PART_BODY = 'part_S15'                  # the carried part (index 14 of the 30 parts)
PARTS_OFFSET = 50                       # qpos: robot 50 (7 free + 43 joints), then the 30 parts (7 each)
START_ROW = {'9312': 488, '7': 487, '9001': 487}
SETTLE_S = 3.0                          # fixed settle before the arm moves; the same for all starts


def planar_transform(qpos, target_xy, target_yaw_deg, part_index=14):
    """Rigid planar transform (x, y, yaw about z) of the robot pelvis and of the carried part, about the pelvis.

    qpos: full recorded row (260). Joints, z, roll, pitch and the other parts are unchanged. The part's world pose gets
    the same rigid transform, so its pose relative to the wrist is preserved. Velocities are not in the record: callers
    use zero velocity (recorded as such in S0-4). Returns a new array."""
    q = np.array(qpos, float)
    from scipy.spatial.transform import Rotation as Rot
    pel = q[0:2].copy()
    yaw0 = Rot.from_quat([q[4], q[5], q[6], q[3]]).as_euler('zyx')[0]          # recorded pelvis yaw (rad)
    dyaw = np.radians(float(target_yaw_deg)) - yaw0
    Rd = Rot.from_euler('z', dyaw)
    new_xy = np.asarray(target_xy, float)
    # pelvis: position about its own xy, then moved to the target
    q[0:2] = new_xy
    qpel = (Rd * Rot.from_quat([q[4], q[5], q[6], q[3]])).as_quat()          # scipy order x,y,z,w
    q[3:7] = [qpel[3], qpel[0], qpel[1], qpel[2]]
    # part: rotate its position about the old pelvis xy, then translate with the pelvis; rotate its quaternion
    a = PARTS_OFFSET + 7 * part_index
    pp = q[a:a + 3].copy()
    rel = Rd.apply(np.array([pp[0] - pel[0], pp[1] - pel[1], pp[2]]))
    q[a:a + 2] = new_xy + rel[:2]
    q[a + 2] = pp[2]
    pq = q[a + 3:a + 7]
    qpart = (Rd * Rot.from_quat([pq[1], pq[2], pq[3], pq[0]])).as_quat()
    q[a + 3:a + 7] = [qpart[3], qpart[0], qpart[1], qpart[2]]
    return q


def relative_part_in_wrist(model, qpos, wrist='right_wrist_yaw_link', part=PART_BODY):
    """Part pose relative to the right wrist (position and rotation vector) at qpos (kinematics only)."""
    import mujoco as mj
    d = mj.MjData(model)
    d.qpos[:model.nq] = qpos[:model.nq]
    mj.mj_kinematics(model, d)
    wb, pb = model.body(wrist).id, model.body(part).id
    Tw = np.eye(4); Tw[:3, :3] = d.xmat[wb].reshape(3, 3); Tw[:3, 3] = d.xpos[wb]
    Tp = np.eye(4); Tp[:3, :3] = d.xmat[pb].reshape(3, 3); Tp[:3, 3] = d.xpos[pb]
    rel = np.linalg.inv(Tw) @ Tp
    from scipy.spatial.transform import Rotation as Rot
    return rel[:3, 3].copy(), Rot.from_matrix(rel[:3, :3]).as_rotvec()


def sole_heights(model, qpos):
    import mujoco as mj
    d = mj.MjData(model)
    d.qpos[:model.nq] = qpos[:model.nq]
    mj.mj_kinematics(model, d)
    return np.array([d.xpos[model.body(b).id][2] for b in ('left_ankle_roll_link', 'right_ankle_roll_link')])
