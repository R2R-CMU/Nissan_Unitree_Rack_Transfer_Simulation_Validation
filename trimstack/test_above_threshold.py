"""TRIM_DOCK_ABOVE_THRESHOLD retry servo: pulses at or above the thresholds, acceptance subset, overshoot and budget."""
import types
import unittest
from unittest import mock

import numpy as np

from . import navigation as nav


def _stub(ex, ey, yaw_deg=0., t=10.):
    s = types.SimpleNamespace(t=t, last_seen=t, retry_t0=t - 1., retries=1, range=0.5, goal=np.array([-0.51, 0.]),
                              y=0., window=(.035, .10), above=None, above_pulses=0, retry_log=[])
    s.range = ex - s.goal[0]          # ex = range + goal[0]
    s.y = s.goal[1] - ey              # ey = goal[1] - y
    s._window_ok = lambda yaw: nav.DestApproach._window_ok(s, yaw)
    s._yaw = np.radians(yaw_deg)
    return s


def _step(s):
    with mock.patch.object(nav, 'ABOVE_ON', True):
        return nav.DestApproach._above_twist(s, s._yaw)


class AboveThreshold(unittest.TestCase):
    def test_in_window_done(self):
        tw, done = _step(_stub(ex=0., ey=0.01, yaw_deg=0.))
        self.assertTrue(done)
        np.testing.assert_allclose(tw, 0.)

    def test_lateral_pulse_at_threshold_speed(self):
        s = _stub(ex=0., ey=0.10, yaw_deg=0.)
        tw, done = _step(s)
        self.assertFalse(done)
        self.assertAlmostEqual(tw[1], nav.ABOVE_VY)            # body frame, zero yaw
        self.assertAlmostEqual(s.above['end'] - s.t, min(nav.ABOVE_PULSE_CAP_S, 0.10 / nav.ABOVE_LAT_RATE))

    def test_lateral_sign_follows_error(self):
        tw, _ = _step(_stub(ex=0., ey=-0.10, yaw_deg=0.))
        self.assertAlmostEqual(tw[1], -nav.ABOVE_VY)

    def test_yaw_turn_in_place_above_threshold(self):
        tw, done = _step(_stub(ex=0., ey=0.0, yaw_deg=6.))
        self.assertFalse(done)
        self.assertAlmostEqual(abs(tw[2]), nav.ABOVE_WZ)
        self.assertLess(tw[2], 0.)                             # yaw +6 deg: turn negative (toward the aim)

    def test_forward_pulse_at_threshold_speed(self):
        tw, done = _step(_stub(ex=0.10, ey=0., yaw_deg=0.))
        self.assertFalse(done)
        self.assertAlmostEqual(tw[0], nav.ABOVE_VX)

    def test_overshoot_fails_without_backward_command(self):
        tw, done = _step(_stub(ex=-0.10, ey=0., yaw_deg=0.))
        self.assertTrue(done)
        np.testing.assert_allclose(tw, 0.)

    def test_pulse_budget(self):
        s = _stub(ex=0., ey=0.10, yaw_deg=0.)
        s.above_pulses = nav.ABOVE_MAX_PULSES
        s._above_k = s.retries
        tw, done = _step(s)
        self.assertTrue(done)

    def test_no_sub_threshold_command(self):
        # every non-zero translational command produced by the servo is at or above the threshold speeds
        for ex, ey in [(0.05, 0.), (0., 0.06), (0., -0.2), (0.02, 0.03)]:
            s = _stub(ex=ex, ey=ey, yaw_deg=0.)
            tw, done = _step(s)
            speed = float(np.hypot(tw[0], tw[1]))
            if speed > 0:
                self.assertGreaterEqual(speed, min(nav.ABOVE_VX, nav.ABOVE_VY) - 1e-9)


if __name__ == '__main__':
    unittest.main()
