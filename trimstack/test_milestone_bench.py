"""Checks for the milestone bench wiring (NOTES 39ae; DEVELOPMENT, default off). Run: python -m unittest trimstack.test_milestone_bench

The pure checks need no simulation or design data. The plan check needs TRIM_ROOT, TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB and the
release flags in the environment (TRIM_PLACE_SUPPORTED_RELEASE, TRIM_RELEASE_SWEPT, TRIM_RELEASE_START_DEPTH,
TRIM_SETDOWN_PRELOAD, TRIM_RETRACT_REVERSED); it is skipped otherwise."""
import os
import unittest

import numpy as np

from trimstack import insert_bench as ib

FLAGS = ('TRIM_PLACE_SUPPORTED_RELEASE', 'TRIM_RELEASE_SWEPT', 'TRIM_RELEASE_START_DEPTH', 'TRIM_SETDOWN_PRELOAD',
         'TRIM_RETRACT_REVERSED')


class GripCommandWeight(unittest.TestCase):
    def test_closed_stages_full_weight(self):
        for name in ('squeeze', 'raise trim', 'align at mouth', 'insert', 'set-down'):
            self.assertEqual(ib.grip_command_weight(name, 0.), 1.)
            self.assertEqual(ib.grip_command_weight(name, 5.), 1.)

    def test_settle_and_free_stages_no_offset(self):
        for name in ('settle', 'retract', 'walk posture', 'open out'):
            self.assertEqual(ib.grip_command_weight(name, 0.), 0.)

    def test_release_ramps_linearly_to_zero(self):
        ramp = ib.GRIP_RELEASE_RAMP_S
        self.assertEqual(ib.grip_command_weight('release', 0.), 1.)
        self.assertAlmostEqual(ib.grip_command_weight('release', ramp / 2), 0.5)
        self.assertEqual(ib.grip_command_weight('release', ramp), 0.)
        self.assertEqual(ib.grip_command_weight('release', 10. * ramp), 0.)

    def test_joint_order_offset_maps_to_named_fingers(self):
        # joint order: thumb 0-2, middle 3-4, index 5-6; motor order of the last 7 actuators: thumb, index, middle
        order = np.arange(43)
        order[36:43] = [36, 37, 38, 41, 42, 39, 40]
        g = np.array([1., 2., 3., 4., 5., 6., 7.])        # joint order
        m = ib.motor_grip_offset(g, order)
        np.testing.assert_allclose(m, [1., 2., 3., 6., 7., 4., 5.])   # index (6,7) lands on motor slots of index
        with self.assertRaises(ValueError):
            ib.motor_grip_offset(g[:6], order)

    def test_offset_is_added_to_fingers_only(self):
        # the composition used in Bench.run: only the last 7 entries (fingers) move, the arm is untouched
        planned = np.arange(43, dtype=float)
        off = np.zeros(7); off[:] = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
        out = np.array(planned, float, copy=True)
        out[-7:] += ib.grip_command_weight('insert', 0.) * off
        np.testing.assert_allclose(out[:-7], planned[:-7])
        np.testing.assert_allclose(out[-7:], planned[-7:] + off)


class BaseAimEquivalence(unittest.TestCase):
    def test_range_offset_minus_6cm_is_the_dx_plus_6_aim(self):
        # the milestone plan base (band_check._base(0.06, 0, 0)) equals the executed base offset dr = -0.06 (x + 0.06)
        b_aim = ib.base_pose_offset(0., 0., dr_m=-0.06)
        expect = np.asarray(ib.DOCK_BASE, float).copy()
        expect[0] += 0.06
        np.testing.assert_allclose(b_aim[:3], expect[:3], atol=1e-9)
        np.testing.assert_allclose(np.abs(b_aim[3:]), np.abs(expect[3:]), atol=1e-9)


class MilestoneGuards(unittest.TestCase):
    @unittest.skipUnless(all(os.environ.get(k) for k in ('TRIM_ROOT', 'TRIM_HOLD_RUN', 'TRIM_CANDIDATE_LIB')),
                         'needs TRIM_ROOT, TRIM_HOLD_RUN and TRIM_CANDIDATE_LIB')
    def test_milestone_refuses_without_release_flags(self):
        if any(os.environ.get(k) == '1' for k in FLAGS):
            self.skipTest('release flags are set in this environment')
        with self.assertRaises(ValueError) as cm:
            ib.plan_variant(ib.ROOT, 'part1-83-66784-c80', 'D01', [0., 0., 0.], milestone=True, mode='insert')
        self.assertIn('TRIM_PLACE_SUPPORTED_RELEASE', str(cm.exception))


class MilestonePlan(unittest.TestCase):
    @unittest.skipUnless(all(os.environ.get(k) for k in ('TRIM_ROOT', 'TRIM_HOLD_RUN', 'TRIM_CANDIDATE_LIB')) and
                         all(os.environ.get(k) == '1' for k in FLAGS), 'needs the milestone environment (see module doc)')
    def test_milestone_plan_has_seven_segments(self):
        # the same plan as test_insert_plan.ReversedRetract, through the bench wiring
        planner, segs, rep, _grid, q_hold, _T, _slots = ib.plan_variant(
            ib.ROOT, 'part1-83-66784-c80', 'D01', [0., 0., 0.], mode='insert', milestone=True,
            plan_base=ib.base_pose_offset(0., 0., dr_m=-0.06))
        self.assertIsNone(rep.get('failure'))
        self.assertEqual(len(segs), 7)
        off = planner.milestone_grip_off
        self.assertEqual(np.shape(off), (7,))
        self.assertTrue(np.all(np.isfinite(off)))
        self.assertEqual(np.shape(q_hold), (50,))


if __name__ == '__main__':
    unittest.main()
