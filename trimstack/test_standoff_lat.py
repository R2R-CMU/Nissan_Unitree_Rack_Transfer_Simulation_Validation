"""TRIM_DEST_STANDOFF_LAT (39at): standing lateral bursts before the approach walk; default off; bounded; re-measured."""
import types
import unittest
from unittest import mock

import numpy as np

from . import navigation as nav


def _app(ey, t=1.0, window=(.03, .0524)):
    return types.SimpleNamespace(t=t, goal=np.array([-.51, 0.]), y=-ey, last_seen=t, window=window,
                                 so_n=0, so_end=None, so_quiet=None, so_sign=0., so_done=False, retry_log=[])


class Standoff(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(nav, 'STANDOFF_LAT_ON', True)
        p.start()
        self.addCleanup(p.stop)

    def test_default_off_never_acts(self):
        with mock.patch.object(nav, 'STANDOFF_LAT_ON', False):
            app = _app(0.12)
            self.assertIsNone(nav._standoff_step(app))
            self.assertEqual(app.so_n, 0)

    def test_burst_sign_follows_error_and_speed_is_table_speed(self):
        app = _app(0.12)            # ey = goal - y = +0.12 (y = -0.12)
        cmd = nav._standoff_step(app)
        self.assertEqual(app.so_n, 1)
        self.assertAlmostEqual(cmd[0], 0.)
        self.assertAlmostEqual(cmd[1], nav.LAT_PULSE_VY)
        app2 = _app(-0.12)
        self.assertAlmostEqual(nav._standoff_step(app2)[1], -nav.LAT_PULSE_VY)

    def test_burst_then_settle_then_remeasure(self):
        app = _app(0.12)
        d = nav.lat_pulse_duration(0.12)
        nav._standoff_step(app)
        app.t = 1.0 + d * 0.5
        self.assertAlmostEqual(nav._standoff_step(app)[1], nav.LAT_PULSE_VY)      # still in the burst
        app.t = 1.0 + d + 0.5
        self.assertEqual(nav._standoff_step(app), (0., 0.))                       # settle: zero command
        app.t = 1.0 + d + nav.LAT_PULSE_SETTLE_S + 0.01
        app.y = -0.05                                                             # the re-measure shows a smaller offset
        app.last_seen = app.t                                                     # a fresh fit at the re-measure
        cmd = nav._standoff_step(app)                                             # |ey| 0.05 is still outside the window: burst 2
        self.assertEqual(app.so_n, 2)
        self.assertIsNotNone(cmd)

    def test_at_most_two_bursts_then_walk(self):
        app = _app(0.12)
        for _ in range(2):
            nav._standoff_step(app)
            app.t += 10.0
            app.so_end = app.so_quiet = None        # settled (test shortcut; the walk timing is not tested here)
            app.last_seen = app.t
        self.assertIsNone(nav._standoff_step(app))
        self.assertTrue(app.so_done)
        self.assertEqual(app.so_n, 2)

    def test_inside_window_no_burst(self):
        app = _app(0.02)
        self.assertIsNone(nav._standoff_step(app))
        self.assertTrue(app.so_done)
        self.assertEqual(app.so_n, 0)

    def test_stale_fit_waits_without_ending(self):
        app = _app(0.12, t=1.0)
        app.last_seen = 0.85                        # fit 0.15 s old: waits, not done
        self.assertEqual(nav._standoff_step(app), (0., 0.))
        self.assertFalse(app.so_done)
        self.assertEqual(app.so_n, 0)

    def test_stale_fit_inside_window_waits_and_does_not_end(self):
        app = _app(0.01, t=1.0)
        app.last_seen = 0.85                        # fit 0.15 s old, offset already inside the window
        self.assertEqual(nav._standoff_step(app), (0., 0.))
        self.assertFalse(app.so_done)

    def test_timeout_extended_only_by_time_used(self):
        app = _app(0.12)
        nav._standoff_step(app)                      # one burst
        d = nav.lat_pulse_duration(0.12)
        app2 = types.SimpleNamespace(ramp_hook=None, so_extra=0.)
        with mock.patch.object(nav, 'STANDOFF_LAT_ON', True):
            self.assertAlmostEqual(nav._approach_timeout_s(app), 5.6 + d + nav.LAT_PULSE_SETTLE_S)
            self.assertAlmostEqual(nav._approach_timeout_s(app2), 5.6)
        with mock.patch.object(nav, 'STANDOFF_LAT_ON', False):
            self.assertAlmostEqual(nav._approach_timeout_s(app), 5.6)


if __name__ == '__main__':
    unittest.main()
