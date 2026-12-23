"""TRIM_ONE_LEG2_VIS interface: triangle reference, odometry carry, gate band, flag default."""
import math
import os
import unittest
from unittest import mock

from trimstack import leg2_vis as L


class Triangle(unittest.TestCase):
    def test_zero_error_gives_zero_reference(self):
        self.assertAlmostEqual(L.triangle_ref(0.0, 0.69, 0.256, 0.28), 0.0)

    def test_reference_sign_follows_error(self):
        self.assertGreater(L.triangle_ref(0.05, 0.69, 0.256, 0.28), 0.0)
        self.assertLess(L.triangle_ref(-0.05, 0.69, 0.256, 0.28), 0.0)

    def test_formula_limit(self):
        # the brief: w d^2 / (4 v); at w = 0.256, d = 0.69, v = 0.28 about 0.109 m
        self.assertAlmostEqual(L.max_sideways(0.69, 0.28, 0.256), 0.256 * 0.69 ** 2 / (4 * 0.28), places=6)

    def test_reference_is_bounded(self):
        self.assertLessEqual(abs(L.triangle_ref(0.5, 0.2, 0.1, 0.28)), math.radians(20.) + 1e-9)


class Carry(unittest.TestCase):
    def test_no_observation_means_no_gate(self):
        tr = L.Leg2Track()
        ok, reason, e, psi = tr.gate(1.0, 0.28, 0.0)
        self.assertFalse(ok)
        self.assertIsNone(e)

    def test_invalid_observation_is_rejected(self):
        tr = L.Leg2Track()
        self.assertFalse(tr.observe(1.0, float('nan'), 0.0, 1.3, valid=True))
        self.assertFalse(tr.observe(1.0, -0.15, 0.0, 1.3, valid=False))
        self.assertIsNone(tr.t)

    def test_odometry_carry_moves_lateral_error(self):
        tr = L.Leg2Track()
        tr.observe(0.0, -0.15, 0.0, 1.3)
        est = tr.propagate(0.2, 0.28, 0.0)          # no yaw: lateral unchanged
        self.assertAlmostEqual(est[0], -0.15, places=6)
        tr.observe(0.0, -0.15, 0.1, 1.3)
        est = tr.propagate(0.2, 0.28, 0.0)          # 0.1 rad heading over 0.2 s moves y
        self.assertNotAlmostEqual(est[0], -0.15, places=4)

    def test_old_observation_is_not_carried(self):
        tr = L.Leg2Track()
        tr.observe(0.0, -0.15, 0.0, 1.3)
        self.assertIsNone(tr.propagate(1.0, 0.28, 0.0))


class Gate(unittest.TestCase):
    def test_band_and_heading(self):
        self.assertTrue(L.in_gate(-0.15, 0.0))
        self.assertFalse(L.in_gate(-0.10, 0.0))
        self.assertFalse(L.in_gate(-0.15, math.radians(4.0)))

    def test_flag_default_off(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop(L.ENV, None)
            self.assertFalse(L.enabled())


if __name__ == '__main__':
    unittest.main()
