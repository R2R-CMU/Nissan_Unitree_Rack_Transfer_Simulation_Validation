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
        self.retries = 0
        self.retry_log = []
        self.ramp_hook = hook
        self.ramp_started = False
        self.ramp_t_end = float('-inf')
        self.ramp_overrun = False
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

    def test_ramp_end_recorded(self):
        nav.RAMP_IN_HOLD = True
        a = _App(_Hook(t_done=3.6), t=2.0, halt=0.5)
        a._gate(np.zeros(43))
        self.assertAlmostEqual(a.ramp_t_end, 2.0 + nav.RAMP_DUR_S)

    def _carry_stub(self, dest_t0=10.0):
        class _Nav:
            pass
        class _C:
            pass
        c = _C()
        c.nav = _Nav()
        c.nav.dest_t0 = dest_t0
        c._left = None
        c._left_early = False
        c.left_hold = np.linspace(0, 1, 7)
        c.t_hold = 0.0
        c.events = []
        c.calls = []
        c._left_ref = lambda t: c.calls.append(t)
        return c

    def test_hook_converts_approach_clock_to_global(self):
        c = self._carry_stub(dest_t0=10.0)
        hook = cy._RampHook(c)
        self.assertFalse(hook.done(1.0))
        hook.start(1.0, np.zeros(43))                    # approach-local 1.0 s = global 11.0 s
        self.assertTrue(c._left_early)
        self.assertAlmostEqual(c._left['t0'], 11.0)
        self.assertAlmostEqual(c.calls[-1], 11.0)       # the reference is evaluated on the global clock
        self.assertFalse(hook.done(1.0 + tplace.LEFT_HOLD_S - 0.1))
        self.assertTrue(hook.done(1.0 + tplace.LEFT_HOLD_S + 0.01))
        hook.start(4.0, np.ones(43))                    # a second start does not restart the ramp
        self.assertAlmostEqual(c._left['t0'], 11.0)

    def test_flags_refuse_when_hook_cannot_act(self):
        saved = (cy.TRANSFER_PLACE, cy.tplace.LEFT_HOLD, cy.pbg.REESTIMATE, cy._SEQ_ON)
        try:
            cy.TRANSFER_PLACE, cy.tplace.LEFT_HOLD, cy.pbg.REESTIMATE, cy._SEQ_ON = True, True, True, False
            cy._ramp_flags_check()                       # all prerequisites: no error
            cy.pbg.REESTIMATE = False
            with self.assertRaises(ValueError):
                cy._ramp_flags_check()
            cy.pbg.REESTIMATE = True
            cy._SEQ_ON = True
            with self.assertRaises(ValueError):
                cy._ramp_flags_check()
        finally:
            cy.TRANSFER_PLACE, cy.tplace.LEFT_HOLD, cy.pbg.REESTIMATE, cy._SEQ_ON = saved

    def test_overrun_margin_is_one_tick(self):
        nav.RAMP_IN_HOLD = True
        a = _App(_Hook(t_done=None), t=2.0)
        a._gate(np.zeros(43))
        a.t = a.ramp_t_end + nav.RAMP_TICK_S / 2
        self.assertTrue(a._gate(np.zeros(43)))           # within the margin: still a ramp tick, no spurious overrun
        self.assertNotIn('ramp overrun', [r['event'] for r in a.retry_log])

    def test_overrun_falls_through_to_decisions(self):
        nav.RAMP_IN_HOLD = True
        h = _Hook(t_done=None)                          # the hook never reports done
        a = _App(h, t=2.0)
        self.assertTrue(a._gate(np.zeros(43)))           # running
        a.t = a.ramp_t_end + .01
        self.assertFalse(nav._ramp_running(a))           # past the window, whatever the hook says
        self.assertFalse(a._gate(np.zeros(43)))          # decisions run
        self.assertEqual(a.retry_log[-1]['event'], 'ramp overrun')

    def test_settle_timeout_counts_from_ramp_end(self):
        nav.RAMP_IN_HOLD = True
        a = _App(_Hook(t_done=3.6), t=2.0, halt=0.5)
        a._gate(np.zeros(43))                            # ramp end at 3.5
        a.t = 3.5 + 2.5 + 0.01
        self.assertTrue(nav._settle_timeout_due(a))
        a.t = 3.5 + 2.4
        self.assertFalse(nav._settle_timeout_due(a))     # the brake alone (0.5 + 2.5) would have fired

    def test_pulse_wait_counts_from_ramp_end(self):
        saved_lat = nav.LAT_PULSE_ON
        nav.LAT_PULSE_ON = True
        nav.RAMP_IN_HOLD = True
        try:
            self._pulse_base_body()
        finally:
            nav.LAT_PULSE_ON = saved_lat

    def _pulse_base_body(self):
        a = _App(_Hook(t_done=3.6), t=2.0, halt=0.5)
        a._gate(np.zeros(43))
        a.lp_n, a.lp_end, a.lp_quiet, a.lp_sign, a.lp_log, a.lp_block, a.lp_free = 0, None, None, 0., [], 0., -np.inf
        self.assertEqual(nav._lat_pulse_base(a), a.ramp_t_end)


class HandOffTests(unittest.TestCase):
    """N1: once the placement stand is up, the placement stays active while the stage is 'stand_test' and no depth has come."""

    def _carry(self, hook_stand):
        class _Nav:
            stage = 'stand_test'
            dest = None
        class _C:
            pass
        c = _C()
        c.nav = _Nav()
        c.place = None
        c.place_status = None
        c.level_gate = None
        c._base_gate = None
        c._left = np.zeros(7)
        c._left_early = True
        c._hook_stand = hook_stand
        c._ramp_hooked = True
        return c

    def test_active_stays_true_after_stand_hand_off(self):
        saved = cy.TRANSFER_PLACE
        cy.TRANSFER_PLACE = True
        try:
            c = self._carry(hook_stand=True)
            self.assertTrue(cy.Carry._place_active(c))           # stand up, stage 'stand_test', no depth yet
            c2 = self._carry(hook_stand=False)
            self.assertFalse(cy.Carry._place_active(c2))        # before the stand: not active (the dock wait owns it)
        finally:
            cy.TRANSFER_PLACE = saved


class BindingTests(unittest.TestCase):
    def test_mission_has_carry_slot(self):
        self.assertIsNone(cy.TransferMission.carry)

    def test_install_hook_binds_dest_and_marks_carry(self):
        saved = (cy.RAMP_IN_HOLD, cy.TRANSFER_PLACE, cy.tplace.LEFT_HOLD, cy.pbg.REESTIMATE, cy._SEQ_ON)
        try:
            cy.RAMP_IN_HOLD, cy.TRANSFER_PLACE, cy.tplace.LEFT_HOLD, cy.pbg.REESTIMATE, cy._SEQ_ON = True, True, True, True, False
            class _Dest:
                brake_hold = True
                ramp_hook = None
            class _C:
                pass
            c = _C()
            c._ramp_hooked = False
            c.nav = type('N', (), {'dest_t0': 0.})()
            d = _Dest()
            cy.Carry.install_ramp_hook(c, d)
            self.assertIsInstance(d.ramp_hook, cy._RampHook)
            self.assertTrue(c._ramp_hooked)
            d2 = _Dest(); d2.brake_hold = False
            with self.assertRaises(ValueError):
                cy.Carry.install_ramp_hook(c, d2)
        finally:
            cy.RAMP_IN_HOLD, cy.TRANSFER_PLACE, cy.tplace.LEFT_HOLD, cy.pbg.REESTIMATE, cy._SEQ_ON = saved


if __name__ == '__main__':
    unittest.main()
