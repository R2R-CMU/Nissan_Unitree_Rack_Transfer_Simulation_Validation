"""TRIM_DEST_RAMP_EARLY (default off, development): the left-arm ramp runs at the approach start with the robot standing.
Stub-based tests of the wait state machine and the brake hand-off; policy inputs only."""
import types
import unittest

import numpy as np

from . import navigation as nav


class _Hook:
    def __init__(self, done_at=None):
        self.started = []
        self.done_at = done_at
        self.now = 0.0

    def start(self, t, joints):
        self.started.append(t)

    def done(self, t):
        return self.done_at is not None and t >= self.done_at


def _app(hook, t=0.6):
    return types.SimpleNamespace(ramp_hook=hook, ramp_started=False, ramp_done_ok=False, ramp_overrun=False,
                                 ramp_t_end=float('-inf'), t=t, retry_log=[], brake_hold=False, reason='')


def _obs():
    return types.SimpleNamespace(joints=np.zeros(50))


class EarlyRampTests(unittest.TestCase):
    def setUp(self):
        self._saved = (nav.RAMP_EARLY, nav.RAMP_IN_HOLD)
        nav.RAMP_EARLY, nav.RAMP_IN_HOLD = True, True

    def tearDown(self):
        nav.RAMP_EARLY, nav.RAMP_IN_HOLD = self._saved

    def wait(self, app, obs=None):
        return nav.DestApproach._early_ramp_wait(app, obs or _obs())

    def test_flag_off_no_wait_no_start(self):
        nav.RAMP_EARLY = False
        h = _Hook(done_at=1.0)
        app = _app(h)
        self.assertFalse(self.wait(app))
        self.assertEqual(h.started, [])

    def test_needs_ramp_in_hold(self):
        nav.RAMP_IN_HOLD = False
        h = _Hook(done_at=1.0)
        app = _app(h)
        self.assertFalse(self.wait(app))
        self.assertEqual(h.started, [])

    def test_stands_while_ramp_runs_then_walks(self):
        h = _Hook(done_at=2.0)
        app = _app(h, t=0.6)
        self.assertTrue(self.wait(app))                  # starts the ramp, stands
        self.assertEqual(h.started, [0.6])
        app.t = 1.5
        self.assertTrue(self.wait(app))                  # still running
        app.t = 2.1
        self.assertFalse(self.wait(app))                 # done: walk
        self.assertTrue(app.ramp_done_ok)
        self.assertEqual(h.started, [0.6])               # started once

    def test_start_once_and_no_restart_after_done(self):
        h = _Hook(done_at=1.0)
        app = _app(h, t=0.6)
        self.wait(app)
        app.t = 1.2
        self.wait(app)
        app.t = 3.0
        self.assertFalse(self.wait(app))
        self.assertEqual(len(h.started), 1)

    def test_overrun_stands_ends_and_is_logged_once(self):
        h = _Hook(done_at=None)                          # never done
        app = _app(h, t=0.6)
        self.wait(app)
        end = 0.6 + nav.RAMP_DUR_S + nav.RAMP_EARLY_SETTLE_S + 0.1
        app.t = end
        self.assertTrue(self.wait(app))                  # overrun: stands, does not walk on
        app.t = end + 0.1
        self.assertTrue(self.wait(app))
        events = [e['event'] for e in app.retry_log]
        self.assertEqual(events.count('early ramp overrun'), 1)
        self.assertFalse(app.ramp_done_ok)               # an overrun is not a completed ramp
        self.assertEqual(app.reason, 'Early ramp not done (overrun)')

    def test_brake_gate_does_not_restart_a_finished_early_ramp(self):
        h = _Hook(done_at=1.0)
        app = _app(h, t=0.6)
        self.wait(app)
        app.t = 1.5
        self.wait(app)
        # the brake calls the gate: the ramp is already done, so no start and no hold
        gate_app = types.SimpleNamespace(brake_hold=True, ramp_hook=h, ramp_started=True, ramp_done_ok=True,
                                         ramp_overrun=False, ramp_t_end=0.6 + nav.RAMP_DUR_S, t=2.0,
                                         ramp_window_met=False, ramp_latch_retry=-1, retries=0, window=None,
                                         ramp_end_logged=True, retry_log=app.retry_log)
        self.assertFalse(nav.DestApproach._ramp_gate(gate_app, np.zeros(50), 0.0))
        self.assertEqual(len(h.started), 1)


class PlaceBeginRecheckTests(unittest.TestCase):
    """place_begin_window_refusal (carry): policy-side recheck; flag off or no window = no refusal."""

    def setUp(self):
        from . import carry as cy
        self.cy = cy
        self._saved = nav.RAMP_EARLY

    def tearDown(self):
        nav.RAMP_EARLY = self._saved

    def _dest(self, ok):
        return types.SimpleNamespace(window=(0.03, 0.0524), _window_ok=lambda yaw: ok)

    def test_flag_off_never_refuses(self):
        nav.RAMP_EARLY = False
        self.assertIsNone(self.cy.place_begin_window_refusal(self._dest(False), 0.0))

    def test_no_window_never_refuses(self):
        nav.RAMP_EARLY = True
        dest = types.SimpleNamespace(window=None, _window_ok=lambda yaw: False)
        self.assertIsNone(self.cy.place_begin_window_refusal(dest, 0.0))

    def test_window_held_proceeds(self):
        nav.RAMP_EARLY = True
        self.assertIsNone(self.cy.place_begin_window_refusal(self._dest(True), 0.0))

    def test_window_lost_refuses(self):
        nav.RAMP_EARLY = True
        why = self.cy.place_begin_window_refusal(self._dest(False), 0.0)
        self.assertIn('window lost before placement', why)


class EarlyLatchHandoffTests(unittest.TestCase):
    """The early ramp hands off to the brake-time gate without setting the window latch."""

    def setUp(self):
        self._saved = (nav.RAMP_EARLY, nav.RAMP_IN_HOLD, nav.DEST_LAT_HOLD_WINDOW)
        nav.RAMP_EARLY, nav.RAMP_IN_HOLD, nav.DEST_LAT_HOLD_WINDOW = True, True, True

    def tearDown(self):
        nav.RAMP_EARLY, nav.RAMP_IN_HOLD, nav.DEST_LAT_HOLD_WINDOW = self._saved

    def test_latch_stays_false_after_early_ramp_and_brake(self):
        h = _Hook(done_at=1.0)
        app = _app(h, t=0.6)
        app.ramp_window_met = False
        app.window = (0.03, 0.0524)
        app._window_ok = lambda yaw: True            # window met at the brake: must NOT latch
        app.retries = 0
        app.ramp_latch_retry = -1
        app.window_met_seen = None
        nav.DestApproach._early_ramp_wait(app, _obs())
        app.t = 1.5
        nav.DestApproach._early_ramp_wait(app, _obs())
        app.brake_hold = True
        app.ramp_end_logged = True
        self.assertFalse(nav.DestApproach._ramp_gate(app, np.zeros(50), 0.0))
        self.assertFalse(app.ramp_window_met)
        self.assertFalse(nav.DestApproach._ramp_latched(app))
        self.assertEqual(len(h.started), 1)

    def test_brake_before_early_ramp_never_latches(self):
        h = _Hook(done_at=1.0)
        app = _app(h, t=0.6)
        app.window = (0.03, 0.0524)
        app._window_ok = lambda yaw: True
        app.retries = 0
        app.ramp_latch_retry = -1
        app.brake_hold = True
        app.ramp_end_logged = False
        nav.DestApproach._ramp_gate(app, np.zeros(50), 0.0)   # brake fired first: in-hold start
        self.assertFalse(app.ramp_window_met)


if __name__ == '__main__':
    unittest.main()
