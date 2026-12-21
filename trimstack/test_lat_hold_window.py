"""TRIM_DEST_LAT_HOLD_WINDOW (default off): no lateral command inside the window in the brake hold; the ramp start is gated on the
window. Stub-based unit tests."""
import types
import unittest

import numpy as np

from . import navigation as nav


def _brake_app(ey, window=(0.03, 0.0524)):
    app = types.SimpleNamespace(nom=None, stage='SONIC brake and settle', last_seen=10.0, t=10.0, range=0.49, goal=np.array([-0.51, 0.065]),
                                y=0.065 - ey, window=window, brake_hold=True, LAT_GAIN=1.35, LAT_CLIP=0.135, halt=None,
                                reason=None, bias=0.0, last_twist=None)
    return app


class LatHoldTests(unittest.TestCase):
    def setUp(self):
        self._saved = nav.DEST_LAT_HOLD_WINDOW

    def tearDown(self):
        nav.DEST_LAT_HOLD_WINDOW = self._saved

    def test_flag_off_keeps_proportional_lateral_inside_window(self):
        nav.DEST_LAT_HOLD_WINDOW = False
        tw = nav._brake_hold_twist(_brake_app(ey=-0.0265), 0.0)
        self.assertNotEqual(tw[1], 0.0)

    def test_flag_on_zeroes_lateral_inside_window(self):
        nav.DEST_LAT_HOLD_WINDOW = True
        tw = nav._brake_hold_twist(_brake_app(ey=-0.0265), 0.0)
        self.assertEqual(tw[1], 0.0)

    def test_flag_on_outside_window_still_commands_lateral(self):
        nav.DEST_LAT_HOLD_WINDOW = True
        tw = nav._brake_hold_twist(_brake_app(ey=-0.05), 0.0)
        self.assertNotEqual(tw[1], 0.0)


class RampGateTests(unittest.TestCase):
    def setUp(self):
        self._saved = (nav.DEST_LAT_HOLD_WINDOW, nav.RAMP_IN_HOLD)
        nav.DEST_LAT_HOLD_WINDOW = True
        nav.RAMP_IN_HOLD = True

    def tearDown(self):
        nav.DEST_LAT_HOLD_WINDOW, nav.RAMP_IN_HOLD = self._saved

    def stub(self, ex, ey, yaw=0.0):
        started = []
        class Hook:
            def start(self, t, joints):
                started.append(t)
            def done(self, t):
                return False
        s = types.SimpleNamespace(brake_hold=True, ramp_hook=Hook(), ramp_started=False, t=10.0, retry_log=[], window=(0.03, 0.0524),
                                  goal=np.array([-0.51, 0.065]), range=ex + 0.51, y=0.065 - ey, last_seen=10.0, range_tol=0.05, band=None)
        s._window_ok = lambda yaw_, _s=s: nav.DestApproach._window_ok(_s, yaw_)
        return s, started

    def test_ramp_not_started_when_window_not_met(self):
        s, started = self.stub(ex=-0.08, ey=-0.05)
        ran = nav.DestApproach._ramp_gate(s, np.zeros(3), 0.0)
        self.assertFalse(ran)
        self.assertEqual(started, [])
        self.assertFalse(s.ramp_started)
        self.assertTrue(any('ramp deferred' in str(e) for e in s.retry_log))

    def test_ramp_starts_when_window_met(self):
        s, started = self.stub(ex=-0.01, ey=-0.02)
        ran = nav.DestApproach._ramp_gate(s, np.zeros(3), 0.0)
        self.assertTrue(ran)
        self.assertEqual(len(started), 1)

    def test_flag_off_starts_regardless_of_window(self):
        nav.DEST_LAT_HOLD_WINDOW = False
        s, started = self.stub(ex=-0.08, ey=-0.05)
        ran = nav.DestApproach._ramp_gate(s, np.zeros(3), 0.0)
        self.assertTrue(ran)
        self.assertEqual(len(started), 1)


if __name__ == '__main__':
    unittest.main()
