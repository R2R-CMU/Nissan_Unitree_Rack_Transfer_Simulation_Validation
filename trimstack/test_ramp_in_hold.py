"""TRIM_DEST_RAMP_IN_HOLD (default off): the left-arm ramp runs in the transfer brake hold; dock-ready waits for it.
Stub-based unit tests (no simulator)."""
import unittest

import numpy as np

from . import navigation as nav
from . import carry as cy
from . import transfer_place as tplace


class _Hook:
    def __init__(self, t_done=None):
        self.started = []
        self.t_done = t_done

    def start(self, t, joints):
        self.started.append((float(t), np.asarray(joints, float)[15:22].copy()))

    def done(self, t):
        return self.t_done is not None and float(t) >= self.t_done


class _App:
    def __init__(self, hook=None, t=2.0, halt=0.5):
        self.nom = None
        self.stage = 'SONIC brake and settle'
        self.t = float(t)
        self.halt = halt
        self.last_seen = self.t
        self.range = 0.0
        self.goal = np.array([0.0, 0.0])
        self.y = 0.0
        self.window = (0.03, 0.0524)
        self.range_tol = 0.05
        self.brake_hold = True
        self.ramp_hook = hook
        self.ramp_started = False
        self.retry_log = []

    def _gate(self, joints):          # same method as DestApproach, bound to the stub
        return nav.DestApproach._ramp_gate(self, joints)


class RampInHoldTests(unittest.TestCase):
    def setUp(self):
        self._saved = nav.RAMP_IN_HOLD

    def tearDown(self):
        nav.RAMP_IN_HOLD = self._saved

    def test_default_is_off(self):
        import os
        if 'TRIM_DEST_RAMP_IN_HOLD' not in os.environ:
            self.assertFalse(nav.RAMP_IN_HOLD)

    def test_gate_off_never_starts_or_waits(self):
        nav.RAMP_IN_HOLD = False
        h = _Hook(t_done=None)
        a = _App(h)
        self.assertFalse(a._gate(np.zeros(43)))
        self.assertEqual(h.started, [])

    def test_gate_starts_once_and_waits_until_done(self):
        nav.RAMP_IN_HOLD = True
        h = _Hook(t_done=3.6)
        a = _App(h, t=2.0)
        self.assertTrue(a._gate(np.arange(43, dtype=float)))
        self.assertEqual(len(h.started), 1)
        a.t = 3.0
        self.assertTrue(a._gate(np.zeros(43)))           # still running: no second start
        self.assertEqual(len(h.started), 1)
        a.t = 3.7
        self.assertFalse(a._gate(np.zeros(43)))          # done: the window decision may run

    def test_pending_only_while_running(self):
        nav.RAMP_IN_HOLD = True
        h = _Hook(t_done=3.6)
        a = _App(h, t=2.0)
        a._gate(np.zeros(43))
        self.assertTrue(nav._ramp_pending(a))
        a.t = 3.7
        self.assertFalse(nav._ramp_pending(a))

    def test_no_hook_no_effect(self):
        nav.RAMP_IN_HOLD = True
        a = _App(None, t=2.0)
        self.assertFalse(a._gate(np.zeros(43)))
        self.assertFalse(nav._ramp_pending(a))

    def test_no_lateral_burst_while_ramp_runs(self):
        nav.RAMP_IN_HOLD = True
        saved_lat = nav.LAT_PULSE_ON
        nav.LAT_PULSE_ON = True
        try:
            h = _Hook(t_done=3.6)
            a = _App(h, t=2.0)
            a.goal = np.array([0.0, 0.088])
            a.lp_n, a.lp_end, a.lp_quiet, a.lp_sign, a.lp_log, a.lp_block, a.lp_free = 0, None, None, 0., [], 0., -np.inf
            a._gate(np.zeros(43))                        # ramp started, not done
            self.assertIsNone(nav._lat_pulse_command(a, 0.0, 0.088, 0.0))
            a.t = 3.7
            self.assertIsNotNone(nav._lat_pulse_command(a, 0.0, 0.088, 0.0))   # done: the post-ramp correction may burst
        finally:
            nav.LAT_PULSE_ON = saved_lat

    def test_ramp_duration_matches_transfer_place(self):
        self.assertAlmostEqual(nav.RAMP_DUR_S, tplace.LEFT_HOLD_S)

    def test_ramp_end_moves_settle_timeout(self):
        nav.RAMP_IN_HOLD = True
        a = _App(_Hook(t_done=3.6), t=2.0, halt=0.5)
        a._gate(np.zeros(43))
        self.assertAlmostEqual(a.ramp_t_end, 2.0 + nav.RAMP_DUR_S)

    def test_carry_hook_start_and_done(self):
        class _C:
            pass
        c = _C()
        c._left = None
        c.left_hold = np.linspace(0, 1, 7)
        c.t_hold = 0.0
        c.events = []
        calls = []
        c._left_ref = lambda t: calls.append(t)
        hook = cy._RampHook(c)
        self.assertFalse(hook.done(1.0))
        hook.start(2.0, np.zeros(43))
        self.assertTrue(c._left_early)                  # placement then starts the stand (as TRIM_PLACE_LEFT_EARLY)
        self.assertAlmostEqual(c._left['t0'], 2.0)
        self.assertFalse(hook.done(2.0 + tplace.LEFT_HOLD_S - 0.1))
        self.assertTrue(hook.done(2.0 + tplace.LEFT_HOLD_S + 0.01))
        hook.start(5.0, np.ones(43))                    # a second start does not restart the ramp
        self.assertAlmostEqual(c._left['t0'], 2.0)


if __name__ == '__main__':
    unittest.main()
