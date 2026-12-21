"""TRIM_DEST_LAT_PULSE (default off): timed lateral bursts in the transfer brake hold. Stub approach, no simulator."""
import os
import unittest

import numpy as np

from . import navigation as nav


class _Stub:
    def __init__(self, ey=0.088, ex=0.0, yaw=0.0, t=2.0, window=(0.03, 0.0524), window_ok=False):
        self.nom = None
        self.stage = 'SONIC brake and settle'
        self.t = float(t)
        self.halt = 0.5
        self.range = 0.0
        self.goal = np.array([ex, ey])     # ex = range + goal[0]; ey = goal[1] - y with y = 0
        self.y = 0.0
        self.window = window
        self.range_tol = 0.05
        self.brake_hold = True
        self.LAT_GAIN, self.LAT_CLIP = 1.35, .135
        self.lp_n, self.lp_end, self.lp_quiet, self.lp_sign, self.lp_log = 0, None, None, 0., []
        self.lp_block, self.lp_free = 0., -np.inf
        self._ok = window_ok

    @property
    def last_seen(self):          # the visual estimate is fresh on every tick of the test
        return self.t

    def _window_ok(self, yaw):
        return self._ok


class LatPulseTests(unittest.TestCase):
    def setUp(self):
        self._saved = nav.LAT_PULSE_ON

    def tearDown(self):
        nav.LAT_PULSE_ON = self._saved

    def test_default_is_off(self):
        if 'TRIM_DEST_LAT_PULSE' not in os.environ:
            self.assertFalse(nav.LAT_PULSE_ON)

    def test_duration_table(self):
        # measured refit points: 88 mm needs 1.29 s (minus) and 1.40 s (plus); above 0.58 m the cap applies
        self.assertAlmostEqual(nav.lat_pulse_duration(-0.088), 1.29, delta=0.01)
        self.assertAlmostEqual(nav.lat_pulse_duration(0.088), 1.35, delta=0.01)
        self.assertAlmostEqual(nav.lat_pulse_duration(1.0), nav.LAT_PULSE_CAP_S)
        self.assertAlmostEqual(nav.lat_pulse_duration(-0.5), 2.42, delta=0.02)

    def test_flag_off_matches_servo(self):
        nav.LAT_PULSE_ON = False
        s = _Stub(ey=0.088)
        tw = nav._brake_hold_twist(s, 0.0)
        self.assertAlmostEqual(float(tw[1]), 1.35 * 0.088, places=6)
        self.assertIsNone(s.lp_end)

    def test_burst_starts_with_sign_and_no_forward(self):
        nav.LAT_PULSE_ON = True
        s = _Stub(ey=0.088, ex=0.0)
        tw = nav._brake_hold_twist(s, 0.0)
        self.assertAlmostEqual(float(tw[1]), nav.LAT_PULSE_VY)
        self.assertAlmostEqual(float(tw[0]), 0.0)
        self.assertEqual(s.lp_n, 1)
        self.assertAlmostEqual(s.lp_end - s.t, nav.lat_pulse_duration(0.088), places=6)
        s2 = _Stub(ey=-0.088, ex=0.0)
        tw2 = nav._brake_hold_twist(s2, 0.0)
        self.assertAlmostEqual(float(tw2[1]), -nav.LAT_PULSE_VY)

    def test_burst_then_zero_settle_then_remeasure(self):
        nav.LAT_PULSE_ON = True
        s = _Stub(ey=0.088)
        nav._brake_hold_twist(s, 0.0)
        end, quiet = s.lp_end, s.lp_quiet
        s.t = end - .01
        self.assertAlmostEqual(float(nav._brake_hold_twist(s, 0.0)[1]), nav.LAT_PULSE_VY)
        s.t = end + .1
        self.assertTrue(np.allclose(nav._brake_hold_twist(s, 0.0), 0.))
        self.assertEqual(s.lp_n, 1)
        s.t = quiet + .01            # re-measure: still outside the window, so a second burst
        self.assertAlmostEqual(float(nav._brake_hold_twist(s, 0.0)[1]), nav.LAT_PULSE_VY)
        self.assertEqual(s.lp_n, 2)

    def test_at_most_n_bursts(self):
        nav.LAT_PULSE_ON = True
        s = _Stub(ey=0.088)
        s.lp_n = nav.LAT_PULSE_N
        tw = nav._brake_hold_twist(s, 0.0)
        self.assertEqual(s.lp_end, None)
        self.assertNotAlmostEqual(float(tw[1]), nav.LAT_PULSE_VY)

    def test_inside_window_no_burst(self):
        nav.LAT_PULSE_ON = True
        s = _Stub(ey=0.02)
        nav._brake_hold_twist(s, 0.0)
        self.assertEqual(s.lp_n, 0)

    def test_range_outside_tolerance_no_burst_and_abort(self):
        nav.LAT_PULSE_ON = True
        s = _Stub(ey=0.088, ex=0.07)
        nav._brake_hold_twist(s, 0.0)
        self.assertEqual(s.lp_n, 0)
        s = _Stub(ey=0.088, ex=0.0)
        nav._brake_hold_twist(s, 0.0)
        s.goal[0] = 0.08             # the range leaves the tolerance during the burst
        s.t += .2
        tw = nav._brake_hold_twist(s, 0.0)
        self.assertIsNone(s.lp_end)
        self.assertNotAlmostEqual(float(tw[1]), nav.LAT_PULSE_VY)
        self.assertEqual(s.lp_log[-1]['event'], 'abort range')
        s.goal[0] = 0.0              # range back in tolerance at once: no new burst until the settle has passed
        s.t += .1
        nav._brake_hold_twist(s, 0.0)
        self.assertEqual(s.lp_n, 1)
        s.t = s.lp_block + .01
        nav._brake_hold_twist(s, 0.0)
        self.assertEqual(s.lp_n, 2)

    def test_start_delay_and_wait_bound(self):
        nav.LAT_PULSE_ON = True
        s = _Stub(ey=0.088, t=2.0)
        s.halt = 1.5                 # 0.5 s after the brake: too early
        nav._brake_hold_twist(s, 0.0)
        self.assertEqual(s.lp_n, 0)
        s.t = 2.6                    # 1.1 s after the brake: starts
        nav._brake_hold_twist(s, 0.0)
        self.assertEqual(s.lp_n, 1)
        s2 = _Stub(ey=-0.5, t=2.0)   # cap burst 2.5 s + 1.5 s settle (6.0 s) does not end inside the wait from this brake
        s2.halt = -8.0
        nav._brake_hold_twist(s2, 0.0)
        self.assertEqual(s2.lp_n, 0)

    def test_pending_covers_quiet_check_after_settle(self):
        nav.LAT_PULSE_ON = True
        s = _Stub(ey=0.088)
        nav._brake_hold_twist(s, 0.0)
        s.t = s.lp_quiet + .2        # settle over, quiet check not yet done
        self.assertTrue(nav._lat_pulse_pending(s, 0.0, 0.088, 0.0))

    def test_pending_false_when_no_burst_can_start(self):
        nav.LAT_PULSE_ON = True
        s = _Stub(ey=0.088, yaw=0.10)   # yaw outside the window: no burst, so no deferral of the retry
        self.assertFalse(nav._lat_pulse_pending(s, 0.0, 0.088, 0.10))

    def test_yaw_outside_window_waits_for_yaw_correction(self):
        nav.LAT_PULSE_ON = True
        s = _Stub(ey=0.088, yaw=0.10)
        tw = nav._brake_hold_twist(s, 0.10)
        self.assertEqual(s.lp_n, 0)
        self.assertLess(float(tw[2]), 0.)    # wz hold still corrects the yaw

    def test_yaw_term_runs_during_burst(self):
        nav.LAT_PULSE_ON = True
        s = _Stub(ey=0.088)
        nav._brake_hold_twist(s, 0.045)      # inside the window yaw (0.0524), outside the hold deadband (0.04)
        self.assertEqual(s.lp_n, 1)
        tw = nav._brake_hold_twist(s, 0.045)
        self.assertAlmostEqual(float(tw[2]), -1.2 * 0.045, places=6)

    def test_pending_and_timeout(self):
        nav.LAT_PULSE_ON = True
        s = _Stub(ey=0.088)
        nav._brake_hold_twist(s, 0.0)
        self.assertTrue(nav._lat_pulse_pending(s, 0.0, 0.088, 0.0))
        s.t = s.lp_quiet + .1
        self.assertTrue(nav._lat_pulse_pending(s, 0.0, 0.088, 0.0))     # bursts remain, window not met
        s.lp_n = nav.LAT_PULSE_N
        self.assertTrue(nav._lat_pulse_pending(s, 0.0, 0.088, 0.0))      # quiet-check grace still running
        s.t = s.lp_free + .1
        self.assertFalse(nav._lat_pulse_pending(s, 0.0, 0.088, 0.0))
        s2 = _Stub(ey=0.088, window_ok=True)
        self.assertFalse(nav._lat_pulse_pending(s2, 0.0, 0.0, 0.0))     # window met: transition may run
        s3 = _Stub(ey=0.088)
        s3.t = s3.halt + nav.LAT_PULSE_WAIT_S + .1
        self.assertFalse(nav._lat_pulse_pending(s3, 0.0, 0.088, 0.0))   # bounded wait


if __name__ == '__main__':
    unittest.main()
