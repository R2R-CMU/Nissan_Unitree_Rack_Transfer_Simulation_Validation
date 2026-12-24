"""Engine-side transfer evaluator. Simulator truth is read here only, never sent to the policy.

Scope: the window from the first carry tick to the stop (docked, failed, or the tick cap). The pick-phase audit
fields are not touched. Gates are development thresholds, labelled as such in the report.
"""
import os

import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation

from .motion import observe_qpos
from .job import ROOT

DRIFT_MM = 5.            # development threshold for in-hand drift, as the retention gate (reported, not a claim)
DRIFT_DEG = 3.
LOST_DIST_M = .35        # part farther than this from the wrist is a lost part
FALL_PELVIS_Z = .5       # pelvis below this height is a fall
FALL_UPRIGHT = .8        # pelvis z-axis component below this is a fall
DOCK_XY_M = .02          # dev corridor threshold on base position at the destination dock
DOCK_YAW_DEG = 2.
HAND_BODY_PREFIX = ('right_hand_',)
HAND_BODY_EXTRA = ('right_wrist_yaw_link',)
# Amendment 14 (evaluation only, default off): periodic carry trace. TRIM_CARRY_TRACE=1 records one row every
# TRIM_CARRY_TRACE_EVERY ticks (default 50 = 20 Hz at the 1 kHz engine tick). Never sent to the policy.
TRACE = os.environ.get('TRIM_CARRY_TRACE', '0') == '1'
TRACE_EVERY = int(os.environ.get('TRIM_CARRY_TRACE_EVERY') or '50')
if TRACE and TRACE_EVERY < 1:
    raise ValueError('TRIM_CARRY_TRACE_EVERY must be >= 1')

# Run B (evaluation only): largest force of each digit on the part. Never sent to the policy.
FORCE = os.environ.get('TRIM_RUN_B') == '1'
DIGITS = ('thumb', 'middle', 'index')


def digit_forces(m, d, digit, obj):
    """Contact forces between each digit and the part: name -> [sum of the magnitudes, magnitude of their vector sum] in N. digit: name for each geom,
    '' for all others; obj: True for the geoms of the part. A digit clamped between two faces has a large sum and a small vector sum."""
    out, f, g = {}, np.zeros(6), d.contact.geom
    for i in np.flatnonzero((obj[g[:, 0]] & (digit[g[:, 1]] != '')) | (obj[g[:, 1]] & (digit[g[:, 0]] != ''))):
        mj.mj_contactForce(m, d, int(i), f)
        first = digit[g[i, 0]]; s = out.setdefault(str(first or digit[g[i, 1]]), [0., np.zeros(3)])
        s[0] += float(np.linalg.norm(f[:3])); s[1] += (1. if first else -1.) * (d.contact.frame[i].reshape(3, 3).T @ f[:3])
    return {k: [a, float(np.linalg.norm(v))] for k, (a, v) in out.items()}


def _yaw(q):
    R = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
    return float(np.arctan2(R[1, 0], R[0, 0]))


class CarryEval:
    def __init__(self, m, part_body, hand_body, dest_slot):
        self.m = m
        self.part = part_body
        self.hand = hand_body
        self.pelvis = m.body('pelvis').id
        self.floor = m.geom('floor').id
        self.fixture = np.isin(m.geom_bodyid, [m.body(x + '_cart').id for x in ('source', 'target')])
        self.obj = m.geom_bodyid == part_body
        self.robot = m.body_rootid[m.geom_bodyid] == self.pelvis
        names = [m.body(i).name for i in range(m.nbody)]
        # Left arm only (shoulder to hand). Left leg bodies are not arm contacts.
        self.left_body = np.array([n.startswith('left_') and any(w in n for w in ('shoulder', 'elbow', 'wrist', 'hand')) for n in names])
        self.hand_body = np.array([n.startswith(HAND_BODY_PREFIX) or n in HAND_BODY_EXTRA for n in names])
        self.dest_slot = dest_slot
        self.goal = observe_qpos(ROOT, dest_slot)
        if dest_slot == 'D01':
            # Transfer dock is the insertion base (carry.INSERT_X/Y, yaw 0), not the unloaded D01 pose.
            from .carry import INSERT_X, INSERT_Y
            self.goal[0], self.goal[1] = INSERT_X, INSERT_Y
            self.goal[3:7] = [1., 0., 0., 0.]
        self.started = False
        self.ticks = 0
        self.ref = None
        self.max_drift_mm = 0.
        self.max_angle_deg = 0.
        self.end = None
        self.counts = dict(part_rack=0, part_floor=0, robot_rack=0, robot_part_other=0, left_arm=0)
        self.left_names = set()
        self.other_names = set()
        self.fall = False
        self.lost = False
        self.first_fault = None
        self.trace = [] if TRACE else None
        self.digit = np.array([next((x for x in DIGITS if names[b].startswith('right_hand_' + x)), '') for b in m.geom_bodyid])
        self.force = {x: dict(largest_sum_n=0., net_then_n=0., t_s=None) for x in DIGITS} if FORCE else None

    def start(self, d, k):
        w = d.xmat[self.hand].reshape(3, 3)
        self.ref = (w.T @ (d.xpos[self.part] - d.xpos[self.hand]), w.T @ d.xmat[self.part].reshape(3, 3))
        self.started = True
        self.start_tick = k

    def tick(self, d, k):
        if not self.started:
            return
        self.ticks += 1
        w = d.xmat[self.hand].reshape(3, 3)
        p = w.T @ (d.xpos[self.part] - d.xpos[self.hand])
        R = w.T @ d.xmat[self.part].reshape(3, 3)
        drift = float(np.linalg.norm(p - self.ref[0]) * 1000)
        ang = float(np.degrees(np.arccos(np.clip((np.trace(self.ref[1].T @ R) - 1) * .5, -1, 1))))
        self.end = (drift, ang)
        self.max_drift_mm = max(self.max_drift_mm, drift)
        self.max_angle_deg = max(self.max_angle_deg, ang)
        before = sum(self.counts.values())
        g = d.contact.geom
        if len(g):
            A, B = g[:, 0], g[:, 1]
            oA, oB = self.obj[A], self.obj[B]
            fA, fB = self.fixture[A], self.fixture[B]
            rA, rB = self.robot[A], self.robot[B]
            lA, lB = self.left_body[self.m.geom_bodyid[A]], self.left_body[self.m.geom_bodyid[B]]
            self.counts['part_rack'] += int(((oA & fB) | (oB & fA)).sum())
            self.counts['part_floor'] += int(((oA & (B == self.floor)) | (oB & (A == self.floor))).sum())
            self.counts['robot_rack'] += int(((rA & fB) | (rB & fA)).sum())
            hit = (rA & oB) | (rB & oA)
            robot_geom = np.where(rA, A, B)[hit]
            bad = ~self.hand_body[self.m.geom_bodyid[robot_geom]]
            self.counts['robot_part_other'] += int(bad.sum())
            self.other_names.update(self.m.body(int(self.m.geom_bodyid[x])).name for x in robot_geom[bad])
            left = (lA & (oB | fB)) | (lB & (oA | fA))
            self.counts['left_arm'] += int(left.sum())
            if self.force is not None:
                for name, (total, net) in digit_forces(self.m, d, self.digit, self.obj).items():
                    if total > self.force[name]['largest_sum_n']:
                        self.force[name] = dict(largest_sum_n=round(total, 2), net_then_n=round(net, 2), t_s=round(float(d.time), 3))
            for x in g[left]:
                self.left_names.update(self.m.body(int(self.m.geom_bodyid[y])).name for y in x)
        if sum(self.counts.values()) > before and self.first_fault is None:
            self.first_fault = k
        R_p = d.xmat[self.pelvis].reshape(3, 3)
        if d.xpos[self.pelvis, 2] < FALL_PELVIS_Z or R_p[2, 2] < FALL_UPRIGHT:
            self.fall = True
        if (np.linalg.norm(d.xpos[self.part] - d.xpos[self.hand]) > LOST_DIST_M or d.xpos[self.part, 2] < .05):
            self.lost = True
        self.last = (k, p, drift, ang)
        if self.trace is not None and (k - self.start_tick) % TRACE_EVERY == 0:
            self.trace.append(self._row(d, k, p, drift, ang))

    def _row(self, d, k, p, drift, ang):
        """One trace row: part-hand distance, part height, pose drift and every contact touching the part or the
        fixtures, grouped by body name. Evaluator-only."""
        g = d.contact.geom
        part_robot, part_fixture, part_floor, left = set(), set(), 0, set()
        for x in g:
            a, b = int(x[0]), int(x[1])
            ba, bb = int(self.m.geom_bodyid[a]), int(self.m.geom_bodyid[b])
            for u, v, bu, bv in ((a, b, ba, bb), (b, a, bb, ba)):
                if self.obj[u]:
                    if self.robot[v]:
                        part_robot.add(self.m.body(int(self.m.geom_bodyid[v])).name)
                    elif self.fixture[v]:
                        part_fixture.add(self.m.body(bv).name)
                    elif v == self.floor:
                        part_floor += 1
                if self.left_body[bu] and (self.obj[v] or self.fixture[v]):
                    left.add(self.m.body(bu).name)
        return dict(tick=int(k), t_rel=round((k - self.start_tick) * 0.001, 3), dist_mm=round(float(np.linalg.norm(p)) * 1000, 2),
                    part_z=round(float(d.xpos[self.part, 2]), 4), drift_mm=round(drift, 2), angle_deg=round(ang, 2),
                    part_robot=sorted(part_robot), part_fixture=sorted(part_fixture), part_floor=part_floor,
                    left_contacts=sorted(left))

    def report(self, d, reason, policy_log, carry_end):
        if self.trace is not None and getattr(self, 'last', None) is not None and (not self.trace or self.trace[-1]['tick'] != self.last[0]):
            # Final row at the stop tick, so the loss or fault that ends the run is always in the trace.
            self.trace.append(self._row(d, *self.last))
        base = d.qpos[:2]
        dx, dy = float(base[0] - self.goal[0]), float(base[1] - self.goal[1])
        dyaw = float(np.degrees(np.arctan2(np.sin(_yaw(d.qpos[3:7]) - _yaw(self.goal[3:7])),
                                            np.cos(_yaw(d.qpos[3:7]) - _yaw(self.goal[3:7])))))
        docked = reason == 'docked with part'
        corridor = bool(docked and abs(dx) <= DOCK_XY_M and abs(dy) <= DOCK_XY_M and abs(dyaw) <= DOCK_YAW_DEG)
        faults = dict(self.counts)
        clean = (self.ticks > 0 and all(v == 0 for v in faults.values()) and not self.fall and not self.lost)
        drift_ok = bool(self.end is not None and self.max_drift_mm <= DRIFT_MM and self.max_angle_deg <= DRIFT_DEG)
        return dict(
            **({} if self.force is None else dict(digit_force=self.force)),
            scope='Engine truth, carry window only (first carry tick to stop). Never sent to the policy.',
            dev_thresholds=dict(drift_mm=DRIFT_MM, drift_deg=DRIFT_DEG, dock_xy_m=DOCK_XY_M, dock_yaw_deg=DOCK_YAW_DEG,
                                lost_dist_m=LOST_DIST_M, fall_pelvis_z_m=FALL_PELVIS_Z),
            label='development; gate 1 pre-walk condition pending',
            ticks=self.ticks,
            stop=reason,
            drift_end_mm=None if self.end is None else round(self.end[0], 3),
            drift_end_deg=None if self.end is None else round(self.end[1], 3),
            drift_max_mm=round(self.max_drift_mm, 3),
            drift_max_deg=round(self.max_angle_deg, 3),
            drift_within_dev_gate=drift_ok,
            faults=faults,
            left_arm_bodies=sorted(self.left_names),
            robot_part_other_bodies=sorted(self.other_names),
            first_fault_tick=self.first_fault,
            fall=self.fall,
            lost_part=self.lost,
            docked=docked,
            base_error=dict(x_m=round(dx, 4), y_m=round(dy, 4), yaw_deg=round(dyaw, 3)),
            corridor_dev_ok=corridor,
            clean_carry=bool(clean),
            policy_events=policy_log,
            carry_end=carry_end,
        ) | (dict(trace=self.trace) if self.trace is not None else {})
