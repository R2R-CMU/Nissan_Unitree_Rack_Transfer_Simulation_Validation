"""Release plan after the insertion: lowering path, then opening and withdrawal path, or a refusal naming the rule that fails.

Inputs are the ESTIMATED state only: the base pose and joints the plan starts from (IK), the base pose and joints the geometry
uses (estimate), the posture, the in-hand part pose (estimate, wrist frame), the closed and open finger angles, and the slot.
No recordings and no simulator truth are read here. The part-to-shelf gap comes from the estimated part pose through the
workcell geometry.

Plan (rack frame = the workcell world axes): the hand goes down by H + OVER + allowance (H = estimated part-to-shelf gap),
the index finger opens over T_OPEN_S while the hand rises LIFT_M, holds T_HOLD_S, then moves straight along -x by L (to the
hand front at X_FRONT_M) in T_WD_S. Joint paths are the IK solutions along these Cartesian paths (smooth, zero speed at
both ends). A rule that breaks raises ReleaseRefused(rule, detail); nothing is returned in that case.

Known limits: the joint friction (0.1 Nm per joint, not in the model) is not represented here; the slot is stored for the
placement check and is not checked here.
"""
import numpy as np
import mujoco as mj
from scipy.interpolate import CubicSpline

from . import insert_route as IR

OVER_M = 1.7e-3                 # overlap of the hand into the part after contact (m)
LIFT_M = 4.0e-3                 # rise of the hand during the opening (m); the planned hand rise is 5.7 mm with the seated contact
T_LOW_S = 2.0                   # lowering duration (s)
T_OPEN_S = 0.5                  # opening duration (s)
T_HOLD_S = 0.3                  # hold after the opening (s)
T_WD_S = 6.0                    # withdrawal duration (s)
X_FRONT_M = -0.108              # hand front at the end of the withdrawal (rack x, m)
DT_S = 0.01                     # sample step of the path (s)
WAIST_BOUND_RAD = 0.9           # waist yaw bound used in the IK for this plan (rad)
DIST_CAP_M = 0.06               # distance query cap (m)
PART_BODY = 'part_S15'
SHELF_GEOM = 'target_row1_shelf'

# Rule limits (mm unless stated). Same values as the reference planner.
LIM_HAND_SHELF_MM = 5.0
LIM_HAND_RACK_MM = 5.0
LIM_PART_WALL_MM = 3.0
LIM_HAND_PART_OPEN_MM = 1.0
LIM_ARM_BODY_MM = 5.0
LIM_BODY_RACK_MM = 30.0
LIM_JOINT_MARGIN_RAD = 0.05
STEP_LIMIT_RAD = 0.08
IK_POS_LIMIT_MM = 0.1
IK_ROT_LIMIT_RAD = 2e-3


class ReleaseRefused(Exception):
    """A rule of the release plan fails. rule names the rule, detail gives the value and the row."""

    def __init__(self, rule, detail):
        super().__init__('%s: %s' % (rule, detail))
        self.rule = rule
        self.detail = detail


def cubic(u):
    """Opening profile of the fingers (same as release_phase.smoothstep)."""
    u = float(np.clip(u, 0.0, 1.0))
    return u * u * (3.0 - 2.0 * u)


def smoothstep(u):
    """Zero speed and acceleration at both ends (quintic)."""
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


class _Geometry:
    """Distances and hand front on the workcell model, state set through the Workcell (its own instance)."""

    def __init__(self, cell):
        self.cell = cell
        m = cell.m
        self.m = m
        self.d = cell.d

        def G(f):
            return [g for g in range(m.ngeom) if m.geom_contype[g] and f(m.body(m.geom_bodyid[g]).name, m.geom(g).name)]
        self.hand = G(lambda b, g: b.startswith(('right_hand', 'right_wrist', 'right_elbow')))
        self.part = G(lambda b, g: b == PART_BODY)
        self.shelf = G(lambda b, g: g == SHELF_GEOM)
        self.rack = G(lambda b, g: g.startswith('target_') and g != SHELF_GEOM)
        self.hand_meshes = [g for g in self.hand if m.body(m.geom_bodyid[g]).name.startswith('right_hand')]
        self.fr = np.zeros(6)

    def set(self, base, arm, waist, fingers, part_T):
        """Full state: base (6 label), arm (7), waist yaw, finger dict (name -> rad), part world 4x4 (or None)."""
        self.cell.set_state(base, np.asarray(arm, float), float(waist), None, part_T)
        for name, v in fingers.items():
            self.d.qpos[self.m.joint(name).qposadr[0]] = float(v)
        mj.mj_kinematics(self.m, self.d)

    def dist_mm(self, A, B):
        m, d = self.m, self.d
        v = DIST_CAP_M
        for a in A:
            for h in B:
                if m.geom_type[h] != 0 and np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[h]) - m.geom_rbound[a] - m.geom_rbound[h] > v:
                    continue
                v = min(v, mj.mj_geomDistance(m, d, a, h, v, self.fr))
        return 1e3 * v

    def hand_front(self):
        m, d = self.m, self.d
        x = -9.0
        for g in self.hand_meshes:
            if m.geom_type[g] == 7:
                k = m.geom_dataid[g]
                V = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
                x = max(x, V[:, 0].max())
            else:
                x = max(x, d.geom_xpos[g][0] + m.geom_rbound[g])
        return x


def _wrist_T(cell, base, q8):
    cell.set_state(base, np.asarray(q8[:7], float), float(q8[7]))
    p, R = cell.wrist()
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def plan_release(*, base_ik, joints_ik, base_est, joints_est, posture, part_in_hand, closed, opened, slot='D01',
                 allowance_m=0.0, posture_est=None):
    """Plan the lowering, opening and withdrawal from the estimated state.

    base_ik, joints_ik: base label (x, y, z, roll, pitch, yaw) and the 8 joints (7 arm + waist yaw) the IK starts from.
    base_est, joints_est: base label and 8 joints the geometry uses (the estimate of the state at the end of the insertion).
    posture: dict joint name -> value for the joints the route does not move.
    part_in_hand: 4x4 part pose in the wrist frame (estimate).
    closed, opened: dict finger joint name -> angle (rad) for the closed and the open hand.
    slot: only 'D01' is validated (the shelf geometry is row 1); other slots are refused.
    allowance_m: extra lowering below H + OVER (m, >= 0). The planned end has only about 0.006 mm of hand-shelf slack
        (see the reproduction test), so any allowance that matters is refused by hand-shelf.
    posture_est: posture of the geometry (waist roll and pitch from the estimate); default = posture.
    The gap error of the estimate does not move the hand (the hand travel is DOWN = H + OVER from the estimate); it moves the
    overlap of the part on the shelf, which is -(gap error) relative to the nominal overlap.

    Returns dict with t_lower, q_lower, t_withdraw, q_withdraw (samples x 8), joint_names, H_m, DOWN_m, L_m, slot, margins.
    Raises ReleaseRefused(rule, detail).
    """
    if allowance_m < 0:
        raise ValueError('allowance_m must be >= 0')
    if slot != 'D01':
        raise ReleaseRefused('slot', 'slot %r is not validated (shelf geometry is row 1; only D01)' % (slot,))
    posture_est = posture if posture_est is None else posture_est
    cell = IR.Workcell(posture=posture)                  # own instance: nothing shared with the caller
    cell.set_posture(posture)
    cell.B0[7], cell.B1[7] = -WAIST_BOUND_RAD, WAIST_BOUND_RAD
    G = _Geometry(cell)
    names = list(IR.ARM_JOINTS) + [IR.WAIST_YAW]
    fing = list(IR.FINGER_JOINTS)
    if set(closed.keys()) != set(fing) or set(opened.keys()) != set(fing):
        raise ValueError('closed and opened must give every finger joint in IR.FINGER_JOINTS')
    lo_hi = cell.m.jnt_range[[cell.m.joint(n).id for n in IR.ARM_JOINTS], :]
    LO, HI = lo_hi[:, 0], lo_hi[:, 1]

    q_end = np.asarray(joints_ik, float)
    q_geo_end = np.asarray(joints_est, float)
    err = q_geo_end[:7] - q_end[:7]
    err_w = float(q_geo_end[7] - q_end[7])
    T0 = _wrist_T(cell, base_ik, q_end)

    # estimated part-to-shelf gap at the end of the insertion (estimated state, closed hand)
    cell.set_posture(posture_est)
    part_world = _wrist_T(cell, base_est, q_geo_end) @ np.asarray(part_in_hand, float)
    G.set(base_est, q_geo_end[:7], q_geo_end[7], closed, part_world)
    H = G.dist_mm(G.part, G.shelf) * 1e-3
    if not H > 0:
        raise ReleaseRefused('gap', 'estimated part-to-shelf gap %.2f mm is not positive' % (1e3 * H))
    if H >= DIST_CAP_M:
        raise ReleaseRefused('gap', 'estimated part-to-shelf gap %.1f mm is at the distance cap' % (1e3 * H))
    cell.set_posture(posture)
    DOWN = H + OVER_M + allowance_m

    def solve(offs, seed):
        out, q = [], seed.copy()
        for o in offs:
            T = T0.copy()
            T[:3, 3] += o
            q2, pe, re = cell._ik_ok(T, q, base_ik)
            if pe > IK_POS_LIMIT_MM or re > IK_ROT_LIMIT_RAD:
                raise ReleaseRefused('ik', 'residual %.3f mm %.5f rad at offset %s' % (pe, re, np.round(o, 4)))
            if abs(q2 - q).max() > STEP_LIMIT_RAD:
                raise ReleaseRefused('step', 'joint step %.3f rad at offset %s' % (abs(q2 - q).max(), np.round(o, 4)))
            q = q2
            out.append(q.copy())
        return np.array(out)

    u1 = np.linspace(0, 1, 15)
    Q1 = solve([[0, 0, -DOWN * u] for u in u1[1:]], q_end)
    S1 = CubicSpline(u1, np.vstack([q_end, Q1]), axis=0)
    Q2 = solve([[0, 0, -DOWN + (DOWN - H + LIFT_M) * u] for u in u1[1:]], Q1[-1])   # ends at -H + LIFT (allowance removed)
    S2 = CubicSpline(u1, np.vstack([Q1[-1], Q2]), axis=0)

    # hand front with the open fingers at the end of the opening
    cell.set_posture(posture_est)
    G.set(base_est, Q2[-1][:7] + err, Q2[-1][7] + err_w, opened, part_world)
    L = G.hand_front() - X_FRONT_M
    cell.set_posture(posture)
    if not L > 0:
        raise ReleaseRefused('withdrawal', 'hand front already at or behind X_FRONT (%.1f mm)' % (1e3 * L))

    u3 = np.linspace(0, 1, 111)
    Q3 = solve([[-L * u, 0, -H + LIFT_M] for u in u3[1:]], Q2[-1])
    S3 = CubicSpline(u3, np.vstack([Q2[-1], Q3]), axis=0)

    t1 = np.arange(0, T_LOW_S + 1e-9, DT_S)
    q1 = S1(smoothstep(t1 / T_LOW_S))
    q1[0] = q_end
    t2 = np.arange(0, T_OPEN_S + T_HOLD_S + T_WD_S + 1e-9, DT_S)
    q2 = np.array([S2(smoothstep(min(t / T_OPEN_S, 1))) if t < T_OPEN_S + T_HOLD_S
                   else S3(smoothstep((t - T_OPEN_S - T_HOLD_S) / T_WD_S)) for t in t2])

    # rule checks on the geometry state along both paths (every 5th sample and the last)
    margins = {}

    def note(key, value, limit, rule, where):
        prev = margins.get(key)
        if prev is None or value < prev[0]:
            margins[key] = (round(float(value), 3), where)
        if value < limit:
            raise ReleaseRefused(rule, '%s = %.3f (limit %.3f) at %s' % (key, value, limit, where))

    closed_v = np.array([closed[n] for n in fing], float)
    opened_v = np.array([opened[n] for n in fing], float)
    part_base_T = part_world
    for label, tt, qq in (('lower', t1, q1), ('withdraw', t2, q2)):
        for i in list(range(0, len(tt), 5)) + [len(tt) - 1]:
            t = tt[i]
            where = '%s t=%.2f' % (label, t)
            uo = 0.0 if label == 'lower' else cubic(min(t / T_OPEN_S, 1.0))     # finger blend: cubic, as the reference
            fingers = {n: (1 - uo) * closed_v[k] + uo * opened_v[k] for k, n in enumerate(fing)}
            arm_geo = qq[i][:7] + err
            waist_geo = qq[i][7] + err_w
            if label == 'lower':
                part_z = -min(H, DOWN * float(smoothstep(t / T_LOW_S)))
            else:
                part_z = -H
            pT = part_base_T.copy()
            pT[2, 3] += part_z
            cell.set_posture(posture_est)
            G.set(base_est, arm_geo, waist_geo, fingers, pT)
            cell.set_posture(posture)
            note('hand-shelf mm', G.dist_mm(G.hand, G.shelf), LIM_HAND_SHELF_MM, 'hand-shelf', where)
            note('hand-rack mm', G.dist_mm(G.hand, G.rack), LIM_HAND_RACK_MM, 'hand-rack', where)
            if label == 'lower':
                note('part-wall mm', G.dist_mm(G.part, G.rack), LIM_PART_WALL_MM, 'part-wall', where)
            elif t >= T_OPEN_S:
                note('hand-part mm', G.dist_mm(G.hand, G.part), LIM_HAND_PART_OPEN_MM, 'hand-part', where)
            F_ = np.array([fingers[k] for k in fing], float)
            c = cell.clearances(base_ik, qq[i][:7], qq[i][7], np.asarray(part_in_hand, float), F_)
            note('arm-body mm', 1e3 * float(c['arm_body'][0]), LIM_ARM_BODY_MM, 'arm-body', where)
            note('body-rack mm', 1e3 * float(c['body_rack'][0]), LIM_BODY_RACK_MM, 'body-rack', where)
            note('joint margin rad', float(np.minimum(qq[i][:7] - LO, HI - qq[i][:7]).min()), LIM_JOINT_MARGIN_RAD, 'joint margin', where)

    # the arm commands the phase machine uses (sampled every DT_S): opening from the lowering end to the lift, withdrawal from the lift
    q_open = np.array([S2(smoothstep(min(t / T_OPEN_S, 1.0))) for t in np.arange(0, T_OPEN_S + 1e-9, DT_S)])
    q_out = np.array([S3(smoothstep(min(s_ / T_WD_S, 1.0))) for s_ in np.arange(0, T_WD_S + 1e-9, DT_S)])
    return {'t_lower': t1, 'q_lower': q1, 't_withdraw': t2, 'q_withdraw': q2, 'q_open': q_open, 'q_out': q_out,
            'dt_plan': DT_S, 'joint_names': names,
            'H_m': H, 'DOWN_m': DOWN, 'L_m': L, 'slot': slot, 'open_s': T_OPEN_S, 'hold_s': T_HOLD_S, 'margins': margins}
