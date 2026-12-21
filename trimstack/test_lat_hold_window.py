"""TRIM_DEST_LAT_HOLD_WINDOW (default off): no lateral command inside the window in the brake hold; the window is checked at
ramp start and latched; quiet flags shared with the settle gate. Stub-based unit tests (policy inputs only)."""
import types
import unittest

import numpy as np

from . import navigation as nav


def _brake_app(ey, window=(0.03, 0.0524), brake_hold=True):
    return types.SimpleNamespace(nom=None, stage='SONIC brake and settle', last_seen=10.0, t=10.0, range=0.49,
                                 goal=np.array([-0.51, 0.065]), y=0.065 - ey, window=window, brake_hold=brake_hold,
                                 LAT_GAIN=1.35, LAT_CLIP=0.135, halt=None, reason=None, bias=0.0, last_twist=None)


class LatHoldTests(unittest.TestCase):
    def setUp(self):
        self._saved = (nav.DEST_LAT_HOLD_WINDOW, nav.LAT_PULSE_ON)
        nav.LAT_PULSE_ON = False

    def tearDown(self):
        nav.DEST_LAT_HOLD_WINDOW, nav.LAT_PULSE_ON = self._saved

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

    def test_no_brake_hold_no_twist(self):
        nav.DEST_LAT_HOLD_WINDOW = True
        tw = nav._brake_hold_twist(_brake_app(ey=-0.05, brake_hold=False), 0.0)
        self.assertEqual(float(np.abs(tw).sum()), 0.0)

    def test_quiet_flags_split_rates_and_gyro(self):
        self.assertEqual(nav.quiet_flags(np.zeros(29), np.zeros(3)), (True, True))
        rates = np.zeros(29)
        rates[5] = 0.25
        self.assertEqual(nav.quiet_flags(rates, np.zeros(3)), (False, True))
        self.assertEqual(nav.quiet_flags(np.zeros(29), np.array([0.15, 0.0, 0.0])), (True, False))


class RampLatchTests(unittest.TestCase):
    def setUp(self):
        self._saved = (nav.DEST_LAT_HOLD_WINDOW, nav.RAMP_IN_HOLD)
        nav.DEST_LAT_HOLD_WINDOW = True
        nav.RAMP_IN_HOLD = True

    def tearDown(self):
        nav.DEST_LAT_HOLD_WINDOW, nav.RAMP_IN_HOLD = self._saved

    def stub(self, ex, ey, yaw=0.0):
        events = dict(started=[], done=False)

        class Hook:
            def start(self, t, joints):
                events['started'].append(t)

            def done(self, t):
                return events['done']
        s = types.SimpleNamespace(brake_hold=True, ramp_hook=Hook(), ramp_started=False, ramp_window_met=False,
                                  ramp_end_logged=False, ramp_overrun=False, ramp_t_end=float('-inf'), t=10.0,
                                  ramp_latch_retry=-1, ramp_done_ok=False, retries=0,
                                  retry_log=[], window=(0.03, 0.0524), goal=np.array([-0.51, 0.065]),
                                  range=ex + 0.51, y=0.065 - ey, last_seen=10.0, range_tol=0.05, band=None)
        s._window_ok = lambda yaw_, _s=s: nav.DestApproach._window_ok(_s, yaw_)
        s._ramp_latched = lambda forced_now=False, _s=s: nav.DestApproach._ramp_latched(_s, forced_now)
        return s, events

    def gate(self, s, yaw=0.0):
        return nav.DestApproach._ramp_gate(s, np.zeros(3), yaw)

    def test_ramp_runs_when_window_not_met_and_is_not_latched(self):
        s, events = self.stub(ex=-0.08, ey=-0.05)
        self.assertTrue(self.gate(s))
        self.assertEqual(len(events['started']), 1)
        self.assertFalse(s.ramp_window_met)
        self.assertFalse(s._ramp_latched())

    def test_window_met_at_ramp_start_latches(self):
        s, events = self.stub(ex=-0.01, ey=-0.02)
        self.assertTrue(self.gate(s))
        self.assertTrue(s.ramp_window_met)
        self.assertFalse(s._ramp_latched())      # not until the ramp completes
        events['done'] = True
        self.gate(s, 0.0)
        self.assertTrue(s._ramp_latched())

    def test_latch_accepts_after_ramp_when_window_is_lost(self):
        s, events = self.stub(ex=-0.01, ey=-0.02)
        self.gate(s)
        s.y = 0.065 + 0.05              # window lost during the ramp (ey -0.05)
        events['done'] = True
        self.assertFalse(self.gate(s, 0.0))      # ramp complete: no longer running
        self.assertTrue(s._ramp_latched())       # the settle decision accepts without a second window check
        ended = [e for e in s.retry_log if e.get('event') == 'ramp end']
        self.assertEqual(len(ended), 1)
        self.assertEqual((ended[0]['win'], ended[0]['latch']), (False, True))

    def test_not_latched_when_window_not_met_at_start(self):
        s, events = self.stub(ex=-0.01, ey=-0.05)
        self.gate(s)
        events['done'] = True
        self.gate(s, 0.0)
        self.assertFalse(s._ramp_latched())

    def test_latch_cleared_by_retry(self):
        s, events = self.stub(ex=-0.01, ey=-0.02)
        self.gate(s)
        events['done'] = True
        self.gate(s, 0.0)
        self.assertTrue(s._ramp_latched())
        s.retries += 1                  # a retry starts: the window must be checked again
        self.assertFalse(s._ramp_latched())

    def test_overrun_does_not_latch(self):
        s, events = self.stub(ex=-0.01, ey=-0.02)
        self.gate(s)
        s.t = s.ramp_t_end + 0.5        # past the overrun margin, hook never done
        self.assertTrue(self.gate(s, 0.0) is False)
        self.assertFalse(s._ramp_latched())

    def test_overrun_then_done_does_not_latch(self):
        s, events = self.stub(ex=-0.01, ey=-0.02)
        self.gate(s)
        s.t = s.ramp_t_end + 0.5
        self.gate(s, 0.0)                # overrun tick
        events['done'] = True
        self.gate(s, 0.0)                # hook reports done later
        self.assertFalse(s._ramp_latched())

    def test_forced_correction_knob_overrides_latch(self):
        s, events = self.stub(ex=-0.01, ey=-0.02)
        self.gate(s)
        self.assertFalse(s._ramp_latched(forced_now=True))

    def test_quiet_key_kept_for_old_readers(self):
        import inspect
        from . import carry
        src = inspect.getsource(carry)
        self.assertIn('quiet=bool(qr_l and qg_l)', src)

    def test_place_begin_record_written_before_planner(self):
        import pathlib
        src = (pathlib.Path(__file__).resolve().parent / 'carry.py').read_text()
        plan = src.index("segs, rep = tplace.plan_insert(self.root, base")
        self.assertLess(src.index("_pb_log = os.environ.get('TRIM_PLACE_BEGIN_LOG'"), plan)
        self.assertLess(src.index("write_place_begin_record(_pb_log"), plan)
        self.assertEqual(src.count("os.environ.get('TRIM_PLACE_BEGIN_LOG'"), 1)   # one place-begin write (NOTES 39an)
        self.assertLess(src.index("json.dump(_rec, _fh)"), plan)
        self.assertIn("win_now=_win_now", src)
        self.assertIn("latched=_latched", src)

    def test_flag_off_no_latch_and_no_new_log_events(self):
        nav.DEST_LAT_HOLD_WINDOW = False
        s, events = self.stub(ex=-0.01, ey=-0.02)
        self.assertTrue(self.gate(s))
        self.assertFalse(s._ramp_latched())
        events['done'] = True
        self.gate(s, 0.0)
        self.assertEqual([e.get('event') for e in s.retry_log], ['ramp start'])
        self.assertNotIn('win', s.retry_log[0])

    def test_ramp_end_logged_once(self):
        s, events = self.stub(ex=-0.01, ey=-0.02)
        self.gate(s)
        events['done'] = True
        for _ in range(3):
            self.gate(s, 0.0)
        self.assertEqual(sum(1 for e in s.retry_log if e.get('event') == 'ramp end'), 1)


if __name__ == '__main__':
    unittest.main()
