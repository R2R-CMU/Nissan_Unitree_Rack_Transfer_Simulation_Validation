"""Tests for the placement base stability and drift gate (place_base_gate). Development; gate pending. Pure logic, no sim."""
import math
import os
import unittest

from trimstack import place_base_gate as pbg


class Stability(unittest.TestCase):
    def test_steady_for_half_second_is_stable(self):
        g = pbg.BaseGate()
        for k in range(8):                       # 0.1 s frames, steady
            g.update(10.0 + 0.1 * k, 0.5, 0.1, 0.09)
        self.assertTrue(g.stable(10.7))

    def test_short_history_is_not_stable(self):
        g = pbg.BaseGate()
        for k in range(3):                       # spans only 0.2 s
            g.update(10.0 + 0.1 * k, 0.5, 0.1, 0.09)
        self.assertFalse(g.stable(10.2))

    def test_range_jump_inside_window_is_not_stable(self):
        g = pbg.BaseGate()
        for k in range(8):
            g.update(10.0 + 0.1 * k, 0.5 + (0.02 if k == 3 else 0.0), 0.1, 0.09)   # 20 mm excursion
        self.assertFalse(g.stable(10.7))

    def test_yaw_spread_over_tolerance_is_not_stable(self):
        g = pbg.BaseGate()
        for k in range(8):
            g.update(10.0 + 0.1 * k, 0.5, 0.1 + math.radians(2.0) * (k / 7.0), 0.09)
        self.assertFalse(g.stable(10.7))

    def test_old_motion_outside_window_does_not_block(self):
        g = pbg.BaseGate()
        g.update(9.0, 0.7, 0.3, 0.09)                  # drift well before the window
        for k in range(8):
            g.update(10.0 + 0.1 * k, 0.5, 0.1, 0.09)
        self.assertTrue(g.stable(10.7))

    def test_wait_timeout(self):
        g = pbg.BaseGate()
        self.assertFalse(g.waiting_too_long(5.0))
        self.assertFalse(g.waiting_too_long(5.0 + pbg.WAIT_MAX_S - 0.1))
        self.assertTrue(g.waiting_too_long(5.0 + pbg.WAIT_MAX_S + 0.1))


class Drift(unittest.TestCase):
    def test_no_drift(self):
        exceeded, dev = pbg.drift((0.5, 0.1, 0.09), (0.5, 0.1, 0.09))
        self.assertFalse(exceeded)
        self.assertEqual(dev, (0.0, 0.0, 0.0))

    def test_range_drift_over_tolerance(self):
        self.assertTrue(pbg.drift((0.5, 0.1, 0.09), (0.512, 0.1, 0.09))[0])

    def test_range_drift_inside_tolerance(self):
        self.assertFalse(pbg.drift((0.5, 0.1, 0.09), (0.508, 0.1, 0.09))[0])

    def test_lateral_drift_over_tolerance(self):
        exceeded, dev = pbg.drift((0.5, 0.1, 0.09), (0.5, 0.1, 0.101))
        self.assertTrue(exceeded)
        self.assertAlmostEqual(dev[2], 11.0, places=1)

    def test_yaw_drift_wraps_and_is_measured(self):
        self.assertFalse(pbg.drift((0.5, math.pi - 0.01, 0.09), (0.5, -math.pi + 0.01, 0.09))[0])
        exceeded, dev = pbg.drift((0.5, 0.0, 0.09), (0.5, math.radians(2.5), 0.09))
        self.assertTrue(exceeded)
        self.assertAlmostEqual(dev[1], 2.5, places=2)

    @unittest.skipIf(os.environ.get('TRIM_PLACE_REESTIMATE') == '1', 'flag set in the environment')
    def test_default_off(self):
        self.assertFalse(pbg.REESTIMATE)


class MissedFrames(unittest.TestCase):
    """A missing fit is 'not yet steady': it does not reset the window, and 4 s of misses rejects."""

    def test_miss_then_steady_fits_pass(self):
        # a miss must not clear the window: 0.3 s of fits before the miss plus 0.2 s after it make 0.5 s
        g = pbg.BaseGate()
        for t in (10.0, 10.1, 10.2):
            g.update(t, 0.5, 0.1, 0.09)
        self.assertFalse(g.miss(10.3))              # a missed frame, no reject
        g.update(10.4, 0.5, 0.1, 0.09)
        g.update(10.5, 0.5, 0.1, 0.09)
        self.assertTrue(g.stable(10.5))

    def test_miss_does_not_reset_the_timer(self):
        g = pbg.BaseGate()
        g.update(5.0, 0.5, 0.1, 0.09)
        self.assertFalse(g.waiting_too_long(5.0))    # the first not-steady call starts the timer (as carry does)
        self.assertFalse(g.miss(5.0 + pbg.WAIT_MAX_S - 0.1))
        self.assertTrue(g.miss(5.0 + pbg.WAIT_MAX_S + 0.1))

    def test_four_seconds_of_misses_reject(self):
        g = pbg.BaseGate()
        t0 = 5.0
        self.assertFalse(g.miss(t0))
        self.assertFalse(g.miss(t0 + 0.1 * 35))     # 3.5 s
        self.assertTrue(g.miss(t0 + pbg.WAIT_MAX_S + 0.1))   # past 4 s: reject

    def test_misses_are_counted(self):
        g = pbg.BaseGate()
        for k in range(3):
            g.miss(1.0 + 0.1 * k)
        self.assertEqual(g.n_miss, 3)


if __name__ == '__main__':
    unittest.main()
