"""Collision-aware carry posture planner (experiment; used only when TRIM_CARRY_QPLAN=1).

Reuses insert_plan's planning copy (the arm model with the part welded to the right wrist) and its
clearance query (InsertPlanner._clearance: part-to-rack and part-to-robot distances, mj_geomDistance).

Objective: weighted squared distance of the right arm and waist from SONIC HOME, with the hand held
near the hold position minus a drop (the part stays in the hand) and the gravity torque of the part about
the wrist no larger than at the hold. Constraints: part clearance >= CLEAR_MIN_M at q_carry and at every
sample of the straight joint path from the hold; joint ranges.
"""
import numpy as np
import mujoco as mj
from scipy.optimize import minimize

from .insert_plan import InsertPlanner, _insert_model, RACK_BODIES, HAND_PREFIX, WRIST_PARENT, PART_BODY, PART_GEOM
from pathlib import Path
from .unloaded import sonic

CLEAR_MIN_M = 0.02
DROP_M = 0.15
# Weights: roll, yaw and wrist joints pulled to HOME hard (p35: they break the hold when far); pitch/elbow free.
WEIGHTS = {'shoulder_pitch': 0.1, 'shoulder_roll': 1.0, 'shoulder_yaw': 1.0, 'elbow': 0.1,
           'wrist_roll': 1.0, 'wrist_pitch': 1.0, 'wrist_yaw': 1.0, 'waist_yaw': 0.5}
PATH_SAMPLES = 40
# The seven right-hand finger joints (the 'close' targets of a grasp library candidate).
FINGER_JOINTS = ['right_hand_thumb_0_joint', 'right_hand_thumb_1_joint', 'right_hand_thumb_2_joint',
                 'right_hand_index_0_joint', 'right_hand_index_1_joint', 'right_hand_middle_0_joint',
                 'right_hand_middle_1_joint']


def _names():
    return ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint',
            'right_elbow_joint', 'right_wrist_roll_joint', 'right_wrist_pitch_joint',
            'right_wrist_yaw_joint', 'waist_yaw_joint']


def _weight(name):
    for k, v in WEIGHTS.items():
        if k in name:
            return v
    return 1.0


def _planning_copy(root):
    """insert_plan's planning copy (approach.xml + part1 welded to the wrist) and its geom sets, without the
    insertion-slot check: the policy's design tree strips the 'compatible' field the check reads."""
    obj = InsertPlanner.__new__(InsertPlanner)
    obj.root = Path(root)
    obj.m, obj.lo, obj.hi, obj.part = _insert_model(obj.root, 'part1')
    obj.mass = float(obj.part['mass_kg'])
    obj.com = np.asarray(obj.part['com_m'], float)
    obj.part_body = obj.m.body(PART_BODY).id
    obj.part_geom = obj.m.geom(PART_GEOM).id
    obj.arm = InsertPlanner._bind_arm(obj)
    obj.rack_geoms, obj.robot_geoms, obj.hand_geoms = [], [], []
    for g in range(obj.m.ngeom):
        name = obj.m.body(obj.m.geom_bodyid[g]).name
        if g in (obj.part_geom, obj.arm.floor) or name == 'world':
            continue
        if name in RACK_BODIES:
            obj.rack_geoms.append(g)
        elif name.startswith(HAND_PREFIX) or name == WRIST_PARENT:
            if obj.m.geom_contype[g] or obj.m.geom_conaffinity[g]:
                obj.hand_geoms.append(g)
        else:
            obj.robot_geoms.append(g)
    return obj


class CarryPlanner:
    def __init__(self, root, dest_slot, base_qpos):
        self.ip = _planning_copy(root)
        self.m = self.ip.m
        self.d = self.ip.arm.d
        self.act = [self.m.actuator(n).id for n in _names()]
        self.jid = [self.m.actuator_trnid[a, 0] for a in self.act]
        self.qadr = np.array([self.m.jnt_qposadr[j] for j in self.jid])
        self.lo = np.array([self.m.jnt_range[j, 0] for j in self.jid])
        self.hi = np.array([self.m.jnt_range[j, 1] for j in self.jid])
        self.home = np.array([float(sonic.HOME[sonic.NAMES.index(n)]) for n in _names()])
        self.w = np.array([_weight(n) for n in _names()])
        self.base = np.asarray(base_qpos, float).copy()
        self.robot_geoms = [g for g in self.ip.robot_geoms
                            if not self.m.body(self.m.geom_bodyid[g]).name.startswith('right_wrist_')]

    def _set(self, qfull, x):
        q = qfull.copy()
        q[self.qadr] = x
        self.d.qpos[:] = q
        mj.mj_kinematics(self.m, self.d)
        return q

    def _grip_torque(self):
        """|gravity torque| of the part about its body origin (the wrist grip), world N*m."""
        d = self.d
        com_w = d.xmat[self.ip.part_body].reshape(3, 3) @ np.asarray(self.ip.com, float)
        return float(np.linalg.norm(np.cross(com_w, [0., 0., -self.ip.mass * 9.81])))

    def clearance(self, qfull, x):
        """(part-to-rack, part-to-robot) like InsertPlanner._clearance, with the wrist chain excluded from the
        robot set: the part is welded at the wrist, so the wrist links are the grip, not a clearance partner."""
        self._set(qfull, x)
        z = np.zeros(6)
        dr = min(mj.mj_geomDistance(self.m, self.d, self.ip.part_geom, g, 0.05, z) for g in self.ip.rack_geoms)
        dl = min(mj.mj_geomDistance(self.m, self.d, self.ip.part_geom, g, 0.05, z) for g in self.robot_geoms)
        return float(dr), float(dl)

    def grasp_normal(self, q_hold, candidate, digit):
        """Unit contact normal (wrist frame) of one digit, pointing from the digit toward the part (the library's
        convention). Computed in the nominal hand model at the candidate's commanded
        closure ('close' joint targets) with the part at its in-hand pose. Uses only the nominal model, the candidate's
        commanded closure and T_part_hand. No run state, no sensed contacts."""
        m, d = self.m, self.d
        qfull = np.asarray(q_hold, float).copy()
        for name in FINGER_JOINTS:
            if name not in candidate['close']:
                raise ValueError('grasp candidate %s has no closure target for %s' % (candidate.get('id'), name))
            qfull[m.jnt_qposadr[m.joint(name).id]] = float(candidate['close'][name])
        d.qpos[:] = qfull
        mj.mj_forward(m, d)
        wid = m.body('right_wrist_yaw_link').id
        geoms = [g for g in self.ip.hand_geoms if m.body(m.geom_bodyid[g]).name.startswith('right_hand_%s' % digit)]
        pads = [g for g in geoms if 'pad' in m.geom(g).name]
        best, best_pts = np.inf, None
        for g in (pads or geoms):
            fromto = np.zeros(6)
            dist = mj.mj_geomDistance(m, d, self.ip.part_geom, g, 0.05, fromto)
            if dist < best:
                best, best_pts = dist, fromto.copy()
        if best_pts is None or best >= 0.05:
            raise ValueError('no %s pad geometry within 0.05 m at the commanded closure' % digit)
        if abs(best) < 1e-4:
            raise ValueError('%s pad at contact depth ~0 at the commanded closure: direction undefined' % digit)
        # fromto runs part -> digit when clear (best > 0) and flips when penetrating (best < 0); dividing by the signed
        # distance gives part -> digit always. The library convention is digit -> part, so negate.
        v = (best_pts[3:6] - best_pts[0:3]) / best
        n_world = -v
        n = d.xmat[wid].reshape(3, 3).T @ n_world
        return (n / np.linalg.norm(n)).tolist()

    def plan(self, q_hold, waist_yaw=None, gravity_deg=None, gravity_ref=None):
        """q_hold: full qpos (nq) of the hold posture. Returns dict with x (8 joint values) and diagnostics.
        gravity_deg (optional, experiment): keep the gravity direction in the wrist frame within this angle of the reference.
        gravity_ref (optional, experiment): unit reference direction in the wrist frame (default: gravity at the hold)."""
        qfull = np.asarray(q_hold, float).copy()
        x0 = qfull[self.qadr].copy()
        self._set(qfull, x0)
        wid = self.m.body('right_wrist_yaw_link').id
        g_world = np.array([0., 0., -1.])
        g_ref = self.d.xmat[wid].reshape(3, 3).T @ g_world              # gravity in the wrist frame at the hold
        if gravity_ref is not None:
            _r = np.asarray(gravity_ref, float)
            g_ref = _r / np.linalg.norm(_r)
        hand0 = self.d.xpos[self.ip.arm.hand].copy()
        target = hand0 + np.array([0., 0., -DROP_M])
        tau0 = self._grip_torque()
        dr0, dl0 = self.clearance(qfull, x0)

        def pos_err(x):
            self._set(qfull, x)
            return self.d.xpos[self.ip.arm.hand] - target

        def cost(x):
            return float(np.sum(self.w * (x - self.home) ** 2) + 1e3 * np.sum(pos_err(x) ** 2))

        def c_clear(x):
            dr, dl = self.clearance(qfull, x)
            return np.array([dr - CLEAR_MIN_M, dl - CLEAR_MIN_M])

        def c_tau(x):
            self._set(qfull, x)
            return np.array([tau0 * 1.02 - self._grip_torque()])

        def c_grav(x):
            self._set(qfull, x)
            g = self.d.xmat[wid].reshape(3, 3).T @ g_world
            return np.array([float(g @ g_ref) - np.cos(np.radians(gravity_deg))])

        lo, hi = self.lo.copy(), self.hi.copy()
        if waist_yaw is not None:                      # fixed waist (e.g. 0 for the navigation stance)
            lo[-1] = hi[-1] = float(waist_yaw)
            x0[-1] = float(waist_yaw)
        res = minimize(cost, x0, method='SLSQP', bounds=list(zip(lo, hi)),
                       constraints=[dict(type='ineq', fun=c_clear), dict(type='ineq', fun=c_tau)]
                       + ([dict(type='ineq', fun=c_grav)] if gravity_deg is not None else []),
                       options=dict(maxiter=200, ftol=1e-7))
        x = res.x
        path_ok, worst = True, np.inf
        for s in np.linspace(0., 1., PATH_SAMPLES):
            xs = x0 + s * (x - x0)
            dr, dl = self.clearance(qfull, xs)
            worst = min(worst, dr, dl)
            if min(dr, dl) < CLEAR_MIN_M:
                path_ok = False
        dr, dl = self.clearance(qfull, x)
        self._set(qfull, x)
        return dict(x=x.tolist(), joints=_names(), success=bool(res.success), message=str(res.message),
                    pos_err_mm=float(np.linalg.norm(pos_err(x)) * 1000.), grip_torque_hold=tau0,
                    grip_torque_plan=self._grip_torque(), dr_m=dr, dl_m=dl, path_ok=path_ok,
                    path_min_clearance_m=float(worst), hold_dr_m=float(dr0), hold_dl_m=float(dl0),
                    cost=float(np.sum(self.w * (x - self.home) ** 2)))


def inhand_from_scene(scene_model, scene_qpos, part_name, wrist='right_wrist_yaw_link'):
    """Relative part pose in the wrist frame (pos, quat wxyz) from a full-scene qpos at the hold.
    Used to set the planning copy's part so its geometry sits where the engine has it in the hand."""
    d = mj.MjData(scene_model)
    d.qpos[:] = scene_qpos
    mj.mj_kinematics(scene_model, d)
    bp = scene_model.body(part_name).id
    bw = scene_model.body(wrist).id
    Rw, pw = d.xmat[bw].reshape(3, 3), d.xpos[bw]
    Rp, pp = d.xmat[bp].reshape(3, 3), d.xpos[bp]
    rel_pos = Rw.T @ (pp - pw)
    rel_R = Rw.T @ Rp
    quat = np.zeros(4)
    mj.mju_mat2Quat(quat, rel_R.flatten())
    return rel_pos, quat


def set_inhand(planner, rel_pos, rel_quat):
    """Write the relative in-hand pose into the planning copy's part body (wrist frame)."""
    b = planner.ip.part_body
    planner.m.body_pos[b] = rel_pos
    planner.m.body_quat[b] = rel_quat
    mj.mj_forward(planner.m, planner.d)


# Nominal in-hand pose of the part1 grasp used for S15 (wrist-frame position m, quaternion wxyz). Measured once
# from the sim at the hold of carry-s15-s7-p11 (t = 17.5 s). Design constant for the planner; it should come from the
# grasp library, not from sim state at run time.
NOMINAL_INHAND = ([0.3113, 0.0732, -0.0782], [0.7979, -0.5617, 0.1262, 0.1785])


def inhand_from_library(T_part_hand):
    """Wrist-frame in-hand pose from the grasp library's candidate transform (4x4, part in hand frame), as
    the in-hand estimator's prior uses it: T_wrist_part = inv(T_part_hand). Design info, no sim state."""
    T = np.linalg.inv(np.asarray(T_part_hand, float))
    quat = np.zeros(4)
    mj.mju_mat2Quat(quat, np.ascontiguousarray(T[:3, :3]).flatten())
    return T[:3, 3].tolist(), quat.tolist()
