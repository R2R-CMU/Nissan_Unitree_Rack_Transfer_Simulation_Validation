"""Tests for the start-offset raise and hold (NOTES 39br task B: --exec-base-dr, --raise-plan-ref, --raise-hold-s).
No simulator: the planner is not built; the segment cut, the guard verdict and the base offsets are checked directly."""
import unittest

import numpy as np

from trimstack import insert_bench as ib


def _raise_seg(n=40):
    a = np.linspace(0., 1., n * 43).reshape(n, 43)
    f = np.zeros((n, 43))
    return ('raise trim', 4.0, a, f)


class RaiseHoldSegments(unittest.TestCase):
    def test_cut_keeps_raise_then_one_hold_of_the_requested_length(self):
        segs = [_raise_seg(), ('insert', 2.0, np.zeros((5, 43)), np.zeros((5, 43)))]
        out = ib.raise_hold_segments(segs, 5.0)
        self.assertEqual([s[0] for s in out], ['raise trim', 'step hold'])
        self.assertIs(out[0], segs[0])
        self.assertEqual(out[1][1], 5.0)

    def test_hold_is_the_last_raise_sample_held_constant(self):
        seg = _raise_seg()
        out = ib.raise_hold_segments([seg], 3.0)
        hold_a = out[1][2]
        self.assertEqual(hold_a.shape, (2, 43))
        np.testing.assert_array_equal(hold_a, np.repeat(seg[2][-1:], 2, 0))

    def test_refuses_a_plan_that_does_not_start_with_the_raise(self):
        with self.assertRaises(ValueError):
            ib.raise_hold_segments([('walk-in', 1.0, np.zeros((2, 43)), np.zeros((2, 43)))], 3.0)
        with self.assertRaises(ValueError):
            ib.raise_hold_segments([], 3.0)


class RaiseGuardVerdict(unittest.TestCase):
    def test_limit_is_inclusive_at_15_mm(self):
        self.assertTrue(ib.raise_guard_verdict([0.0150, 0.080])['ok'])
        self.assertFalse(ib.raise_guard_verdict([0.0149, 0.080])['ok'])

    def test_reports_the_minimum_and_the_sample_count(self):
        v = ib.raise_guard_verdict([0.040, 0.022, 0.061])
        self.assertEqual(v['n'], 3)
        self.assertAlmostEqual(v['min_mm'], 22.0, places=6)
        self.assertEqual(v['limit_mm'], ib.RAISE_GUARD_LIMIT_MM)

    def test_no_samples_refuses(self):
        v = ib.raise_guard_verdict([])
        self.assertFalse(v['ok'])
        self.assertEqual(v['n'], 0)

    def test_non_finite_distance_is_refused(self):
        v = ib.raise_guard_verdict([0.040, float('nan')])
        self.assertFalse(v['ok'])
        self.assertIsNone(v['min_mm'])

    def test_query_cap_is_reported_as_a_lower_bound(self):
        v = ib.raise_guard_verdict([0.050, 0.051])
        self.assertTrue(v['ok'])
        self.assertTrue(v['capped'])

    def test_limit_is_unchanged_from_the_raise_limit(self):
        self.assertEqual(ib.RAISE_GUARD_LIMIT_MM, 15.0)


class ExecBaseRange(unittest.TestCase):
    def test_positive_range_moves_the_executed_base_back(self):
        b0 = np.asarray(ib.DOCK_BASE, float)
        b = ib.base_pose_offset(0., 0., dr_m=0.029)
        self.assertAlmostEqual(float(b[0]), float(b0[0]) - 0.029, places=9)
        self.assertAlmostEqual(float(b[1]), float(b0[1]), places=9)

    def test_lateral_and_yaw_offsets_with_range_compose(self):
        b = ib.base_pose_offset(0.0605, -4.5, dr_m=0.029)
        b0 = np.asarray(ib.DOCK_BASE, float)
        self.assertAlmostEqual(float(b[0]), float(b0[0]) - 0.029, places=9)
        self.assertAlmostEqual(float(b[1]), float(b0[1]) + 0.0605, places=9)
        self.assertAlmostEqual(float(np.linalg.norm(b[3:])), 1.0, places=9)


class RaisePlanReference(unittest.TestCase):
    def test_reference_base_is_a_unit_quaternion_at_the_present_stand(self):
        ref = np.asarray(ib.RAISE_PLAN_BASE_REF, float)
        self.assertEqual(ref.shape, (7,))
        self.assertAlmostEqual(float(np.linalg.norm(ref[3:])), 1.0, places=5)
        self.assertAlmostEqual(float(ref[0]), -0.45, places=6)


if __name__ == '__main__':
    unittest.main()
