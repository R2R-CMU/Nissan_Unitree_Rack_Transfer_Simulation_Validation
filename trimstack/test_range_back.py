"""TRIM_DEST_RANGE_BACK (default off): backward burst in the retry servo on a range overshoot. Stub-based unit tests."""
import os
import unittest

import numpy as np

from . import navigation as nav


class _Stub:
    def __init__(self, ex=-0.08, ey=0.0, yaw=0.0, t=10.0, retries=1):
        self.range = float(ex)            # goal[0] = 0, so ex = range
        self.goal = np.array([0.0, 0.0])
        self.y = -float(ey)               # ey = goal[1] - y
        self.t = float(t)
        self.retries = retries
        self.window = (0.03, 0.0524)
        self.range_tol = 0.05
        self.retry_ex_m = 0.03
        self.retry_yaw_rad = 0.04
        self.LAT_GAIN, self.LAT_CLIP, self.LAT_MIN, self.FWD_MIN = 1.35, 0.135, 0.0, 0.0
        self.retry_log = []
        self.retry_t0 = t
        self.rb_k = None


class RangeBackTests(unittest.TestCase):
    def setUp(self):
        self._saved = nav.RANGE_BACK_ON

    def tearDown(self):
        nav.RANGE_BACK_ON = self._saved

    def test_default_is_off(self):
        if 'TRIM_DEST_RANGE_BACK' not in os.environ:
            self.assertFalse(nav.RANGE_BACK_ON)

    def test_duration_table(self):
        self.assertAlmostEqual(nav.range_back_duration(0.0), 0.0, places=6)
        self.assertAlmostEqual(nav.range_back_duration(0.036), 0.4, delta=0.01)
        self.assertAlmostEqual(nav.range_back_duration(0.05), 0.44, delta=0.02)   # the 9312 overshoot scale
        self.assertAlmostEqual(nav.range_back_duration(0.277), 1.0, delta=0.01)
        self.assertAlmostEqual(nav.range_back_duration(0.9), nav.RANGE_BACK_CAP_S)  # cap

    def test_flag_off_retry_unchanged(self):
        nav.RANGE_BACK_ON = False
        s = _Stub(ex=-0.08)
        tw, done = nav.DestApproach._retry_twist(s, 0.0)
        self.assertEqual(s.retry_log, [])
        self.assertAlmostEqual(float(tw[0]), 0.0)
        self.assertTrue(done)                # the old rule: ex <= 0.03 is done (the overshoot is not corrected)

    def test_overshoot_starts_backward_burst(self):
        nav.RANGE_BACK_ON = True
        s = _Stub(ex=-0.08)
        tw, done = nav.DestApproach._retry_twist(s, 0.0)
        self.assertAlmostEqual(float(tw[0]), -nav.RANGE_BACK_VX)
        self.assertFalse(done)
        self.assertEqual(s.retry_log[-1]['event'], 'range back')
        self.assertAlmostEqual(s.rb_end - s.t, nav.range_back_duration(0.08), places=6)

    def test_burst_then_settle_then_done_when_in_window(self):
        nav.RANGE_BACK_ON = True
        s = _Stub(ex=-0.06)
        nav.DestApproach._retry_twist(s, 0.0)
        s.t = s.rb_end + .1
        tw, done = nav.DestApproach._retry_twist(s, 0.0)
        self.assertAlmostEqual(float(tw[0]), 0.0)          # settle: no forward command
        self.assertFalse(done)
        s.t = s.rb_quiet + .1
        s.range = 0.0                                        # the window is met after the settle
        tw, done = nav.DestApproach._retry_twist(s, 0.0)
        self.assertTrue(done)

    def test_budget_per_attempt(self):
        nav.RANGE_BACK_ON = True
        s = _Stub(ex=-0.08)
        for _ in range(nav.RANGE_BACK_MAX):
            nav.DestApproach._retry_twist(s, 0.0)
            s.t = s.rb_quiet + .1
        tw, _ = nav.DestApproach._retry_twist(s, 0.0)
        self.assertEqual(s.rb_n, nav.RANGE_BACK_MAX)
        self.assertFalse(float(tw[0]) < 0.0)                 # exhausted: no further backward burst
        s.retries += 1                                        # a new attempt has its own budget
        nav.DestApproach._retry_twist(s, 0.0)
        self.assertEqual(s.rb_n, 1)

    def test_no_dead_band_between_trigger_and_done(self):
        nav.RANGE_BACK_ON = True
        s = _Stub(ex=-0.04)                  # outside the done bound, inside the window: must back up, not stall
        tw, done = nav.DestApproach._retry_twist(s, 0.0)
        self.assertFalse(done)
        self.assertAlmostEqual(float(tw[0]), -nav.RANGE_BACK_VX)

    def test_settle_is_zero_forward_with_fwd_min(self):
        nav.RANGE_BACK_ON = True
        s = _Stub(ex=-0.08)
        s.FWD_MIN = 0.15
        nav.DestApproach._retry_twist(s, 0.0)
        s.t = s.rb_end + .1
        tw, _ = nav.DestApproach._retry_twist(s, 0.0)
        self.assertAlmostEqual(float(tw[0]), 0.0)

    def test_forward_still_works_when_short(self):
        nav.RANGE_BACK_ON = True
        s = _Stub(ex=0.10)
        tw, done = nav.DestApproach._retry_twist(s, 0.0)
        self.assertGreater(float(tw[0]), 0.0)
        self.assertFalse(done)


if __name__ == '__main__':
    unittest.main()
