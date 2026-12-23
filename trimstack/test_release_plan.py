"""Release plan tests. The reproduction test needs the reference files of the case 5c end state, read from the directory in
REL_REF_DIR (lead_OUT2_stop8_slow14.npz, case5c.npz, open_by_name.json, rel_lower.npz, rel_withdraw.npz); it FAILS when the
variable is unset (no silent skip). The model comes from TRIM_ROOT (read only). Reference-derived values here are test
inputs: the estimate of the part pose in hand is taken from the case 5c truth (test only), the plan itself reads no truth."""
import json
import os
import time
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import insert_route as IR
from trimstack import release_plan as RPL


def _reference_env():
    """REL_REF_DIR: lead_OUT2_stop8_slow14.npz, rel_lower.npz, rel_withdraw.npz; REL_CASE5C: case5c.npz; REL_OPEN_JSON: open_by_name.json."""
    names = ('REL_REF_DIR', 'REL_CASE5C', 'REL_OPEN_JSON')
    missing = [n for n in names if not os.environ.get(n)]
    if missing:
        return None, 'set %s (no silent skip)' % ', '.join(missing)
    return tuple(os.environ[n] for n in names), None


def _label(pos, wxyz):
    """Base label (x, y, z, roll, pitch, yaw) from a position and a wxyz quaternion (same convention as the reference planner)."""
    R = Rotation.from_quat([wxyz[1], wxyz[2], wxyz[3], wxyz[0]])
    yaw, pitch, roll = R.as_euler('zyx')
    return np.r_[np.asarray(pos, float), roll, pitch, yaw]


def _mat(pos, wxyz):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([wxyz[1], wxyz[2], wxyz[3], wxyz[0]]).as_matrix()
    T[:3, 3] = pos
    return T


def _reference_inputs(ref, case5c, open_json):
    P = np.load(os.path.join(ref, 'lead_OUT2_stop8_slow14.npz'), allow_pickle=True)
    names = [str(n) for n in P['joint_names']]
    posture = {str(k): float(v) for k, v in zip(P['posture_names'], P['posture_values'])}
    posture.update({str(n): float(v) for n, v in zip(P['leg_names'], P['leg_rows'][-1])})
    cell = IR.Workcell(posture=posture)
    m, d = cell.m, cell.d
    z = np.load(case5c, allow_pickle=True)
    qs = z['qpos'][-1].copy()
    adr = [m.joint(n).qposadr[0] for n in names]
    OPEN = json.load(open(open_json))
    part = m.body('part_S15').id
    pa = m.jnt_qposadr[m.body_jntadr[part]]
    q_end = np.asarray(P['q'][-1], float)
    base_ik = _label(P['base_ref_pos'][-1], P['base_ref_quat'][-1])
    base_est = _label(qs[0:3], qs[3:7])
    joints_est = qs[adr]
    # geometry posture: the true waist roll and pitch of the state (the IK keeps the planned posture)
    posture_est = dict(posture)
    posture_est[IR.WAIST_ROLL] = float(qs[m.joint(IR.WAIST_ROLL).qposadr[0]])
    posture_est[IR.WAIST_PITCH] = float(qs[m.joint(IR.WAIST_PITCH).qposadr[0]])
    # in-hand part pose (wrist frame) from the case 5c truth: the estimate the plan would get
    wrist_true = IR.Workcell(posture=posture_est)
    wrist_true.set_posture(posture_est)
    wrist_true.set_state(base_est, joints_est[:7], float(joints_est[7]))
    p, R = wrist_true.wrist()
    Tw = np.eye(4)
    Tw[:3, :3], Tw[:3, 3] = R, p
    part_world = _mat(qs[pa:pa + 3], qs[pa + 3:pa + 7])
    part_in_hand = np.linalg.inv(Tw) @ part_world
    closed = {n: float(qs[m.joint(n).qposadr[0]]) for n in OPEN}
    return dict(P=P, z=z, posture=posture, posture_est=posture_est, base_ik=base_ik, joints_ik=q_end, base_est=base_est,
                joints_est=joints_est, part_in_hand=part_in_hand, closed=closed, opened=OPEN)


class Reproduction(unittest.TestCase):
    def test_reproduces_the_reference_paths_within_half_a_mrad(self):
        env, why = _reference_env()
        if env is None:
            self.fail(why)
        ref, case5c, open_json = env
        inp = _reference_inputs(ref, case5c, open_json)
        t0 = time.time()
        plan = RPL.plan_release(base_ik=inp['base_ik'], joints_ik=inp['joints_ik'], base_est=inp['base_est'],
                                joints_est=inp['joints_est'], posture=inp['posture'], posture_est=inp['posture_est'],
                                part_in_hand=inp['part_in_hand'], closed=inp['closed'], opened=inp['opened'], slot='D01')
        elapsed = time.time() - t0
        self.assertLess(elapsed, 60.0, 'the plan must run under one minute (%.1f s)' % elapsed)
        lo = np.load(os.path.join(ref, 'rel_lower.npz'))
        wd = np.load(os.path.join(ref, 'rel_withdraw.npz'))
        self.assertEqual(list(plan['joint_names']), [str(n) for n in lo['joint_names']])
        self.assertEqual(plan['q_lower'].shape, lo['q'].shape)
        self.assertEqual(plan['q_withdraw'].shape, wd['q'].shape)
        e1 = float(np.max(np.abs(plan['q_lower'] - lo['q'])))
        e2 = float(np.max(np.abs(plan['q_withdraw'] - wd['q'])))
        self.assertLess(e1, 5e-4, 'lowering differs by %.3f mrad' % (1e3 * e1))
        self.assertLess(e2, 5e-4, 'withdrawal differs by %.3f mrad' % (1e3 * e2))
        self.assertEqual(plan['slot'], 'D01')


class GapEstimate(unittest.TestCase):
    """What a gap estimate error does. The hand travel is set by the estimate (DOWN = H_est + OVER), so an error e in the
    gap changes the overlap by -e and the force by about 341 N/m x overlap; the hand-to-shelf distance at the planned end
    does not change. Extra lowering (allowance_m) does change the hand-shelf distance: the planned end has only 0.11 mm of
    slack above the 5 mm rule, so any allowance above that is refused."""

    @classmethod
    def setUpClass(cls):
        env, why = _reference_env()
        if env is None:
            raise unittest.SkipTest(why)   # sensitivity tests only; the reproduction test fails without the variables
        cls.inp = _reference_inputs(*env)

    def _plan(self, allowance=0.0):
        inp = self.inp
        return RPL.plan_release(base_ik=inp['base_ik'], joints_ik=inp['joints_ik'], base_est=inp['base_est'],
                                joints_est=inp['joints_est'], posture=inp['posture'], posture_est=inp['posture_est'],
                                part_in_hand=inp['part_in_hand'], closed=inp['closed'], opened=inp['opened'],
                                allowance_m=allowance)

    def test_the_planned_end_has_almost_no_hand_shelf_slack(self):
        base = self._plan()
        self.assertGreaterEqual(base['margins']['hand-shelf mm'][0], 5.0)
        self.assertLess(base['margins']['hand-shelf mm'][0], 5.05)

    def test_extra_lowering_of_half_a_mm_is_refused_by_the_hand_shelf_rule(self):
        with self.assertRaises(RPL.ReleaseRefused) as cm:
            self._plan(allowance=0.0005)
        self.assertEqual(cm.exception.rule, 'hand-shelf')

    def test_overlap_and_force_for_a_two_mm_gap_error(self):
        H = self._plan()['H_m']
        over = RPL.OVER_M
        # the true gap 2 mm smaller than estimated: contact 2 mm earlier, overlap 3.7 mm, about 1.26 N at 341 N/m
        ov_over = (H + over) - (H - 0.002)
        self.assertAlmostEqual(ov_over, 3.7e-3, places=6)
        self.assertAlmostEqual(341.0 * ov_over, 1.26, places=1)
        # the true gap 2 mm larger: overlap -0.3 mm, no contact, the 'no load change' exit
        ov_under = (H + over) - (H + 0.002)
        self.assertAlmostEqual(ov_under, -0.3e-3, places=6)


class Refusals(unittest.TestCase):
    def test_a_slot_other_than_d01_is_refused(self):
        with self.assertRaises(RPL.ReleaseRefused) as cm:
            RPL.plan_release(base_ik=np.zeros(6), joints_ik=np.zeros(8), base_est=np.zeros(6), joints_est=np.zeros(8),
                             posture={}, part_in_hand=np.eye(4), closed={}, opened={}, slot='D07')
        self.assertEqual(cm.exception.rule, 'slot')

    def test_a_negative_allowance_is_refused(self):
        with self.assertRaises(ValueError):
            RPL.plan_release(base_ik=np.zeros(6), joints_ik=np.zeros(8), base_est=np.zeros(6), joints_est=np.zeros(8),
                             posture={}, part_in_hand=np.eye(4), closed={}, opened={}, allowance_m=-0.001)

    def test_refusal_carries_the_rule_name(self):
        exc = RPL.ReleaseRefused('joint margin', 'x')
        self.assertEqual(exc.rule, 'joint margin')
        self.assertIn('joint margin', str(exc))


if __name__ == '__main__':
    unittest.main()
