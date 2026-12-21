"""Unit tests: planned-rate derivative and the velocity-reference damping term (TRIM_ARM_VEL_REF).
Pure numerics on the shared law (transfer_place.planned_rate, pd_damping, SegmentTrack.step). Development."""
import unittest
from unittest import mock

import numpy as np

from trimstack import transfer_place as tp


def _pose(angles, u, seconds):
    """Interpolated posture at fraction u of the segment (the same smoothstep the track uses), as a function of u."""
    k, s = tp._smooth_index(u, len(angles))
    return angles[k] + s * (angles[k + 1] - angles[k])


class PlannedRateTest(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(3)
        self.angles = rng.normal(size=(4, 43)) * 0.3
        self.seconds = 2.0

    def test_matches_finite_difference_of_the_track(self):
        h = 1e-6
        for u in (0.1, 0.3, 0.5, 0.7, 0.9):
            du = h / self.seconds
            fd = (_pose(self.angles, u + du, self.seconds) - _pose(self.angles, u - du, self.seconds)) / (2 * h)
            rate = tp.planned_rate(self.angles, u, self.seconds)
            self.assertTrue(np.allclose(rate, fd, atol=1e-4), (u, np.abs(rate - fd).max()))

    def test_zero_at_segment_ends_and_for_a_hold(self):
        self.assertTrue(np.allclose(tp.planned_rate(self.angles, 0.0, self.seconds), 0.0))
        self.assertTrue(np.allclose(tp.planned_rate(self.angles, 1.0, self.seconds), 0.0))
        self.assertTrue(np.allclose(tp.planned_rate(self.angles[:1], 0.5, self.seconds), 0.0))
        self.assertTrue(np.allclose(tp.planned_rate(self.angles, 0.5, 0.0), 0.0))


class DampingTest(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(5)
        self.kd = np.abs(rng.normal(size=43)) + 0.1
        self.qd = rng.normal(size=43)
        self.ref = rng.normal(size=43)

    def test_flag_off_is_rate_to_zero_and_bit_identical(self):
        with mock.patch.object(tp, 'ARM_VEL_REF', False):
            got = tp.pd_damping(self.kd, self.qd, self.ref)
        self.assertTrue(np.array_equal(got, -self.kd * self.qd))

    def test_flag_on_damps_toward_the_planned_rate(self):
        with mock.patch.object(tp, 'ARM_VEL_REF', True):
            got = tp.pd_damping(self.kd, self.qd, self.ref)
        self.assertTrue(np.allclose(got, self.kd * (self.ref - self.qd)))

    def test_track_step_flag_off_matches_original_formula(self):
        angles = np.linspace(0, 1, 3)[:, None] * np.ones((1, 43)) * 0.2
        ff = np.zeros((3, 43))
        kp = np.full(43, 50.)
        limit = np.full(43, 1e3)
        seg = [('insert', 1.0, angles, ff)]
        order = np.arange(43)
        sensed = np.zeros(43) + 0.01
        rates = self.qd
        with mock.patch.object(tp, 'ARM_VEL_REF', False):
            tr = tp.SegmentTrack(seg, kp, self.kd, limit)
            cmd, _ = tr.step(sensed, rates, order)
        target = tr.last_target
        expect = 0. + kp * (target - sensed) - self.kd * rates
        self.assertTrue(np.allclose(cmd, np.clip(expect, -limit, limit), atol=0, rtol=0))

    def test_track_step_flag_on_uses_planned_rate(self):
        angles = np.linspace(0, 1, 3)[:, None] * np.ones((1, 43)) * 0.2
        ff = np.zeros((3, 43))
        kp = np.full(43, 50.)
        limit = np.full(43, 1e3)
        seg = [('insert', 1.0, angles, ff)]
        order = np.arange(43)
        sensed = np.zeros(43) + 0.01
        rates = self.qd
        with mock.patch.object(tp, 'ARM_VEL_REF', True):
            tr = tp.SegmentTrack(seg, kp, self.kd, limit)
            tr.t = 0.4
            cmd, _ = tr.step(sensed, rates, order)
        target = tr.last_target
        u = tr.t / 1.0
        ref = tp.planned_rate(angles, u, 1.0)
        expect = kp * (target - sensed) + self.kd * (ref - rates)
        self.assertTrue(np.allclose(cmd, expect))


if __name__ == '__main__':
    unittest.main()
