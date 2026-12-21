"""TRIM_DEST_RAMP_EARLY (default off, development): the left-arm ramp runs at the approach start with the robot standing.
Stub-based tests of the approach state machine (through the real tick branch, _walk), the gating, the ramp-end record, the
place-begin window recheck and the place-begin record. Policy inputs only; no simulator."""
import json
import os
import shutil
import tempfile
import types
import unittest

import numpy as np

from . import navigation as nav
from . import carry as cy


def _load(path):
    with open(path) as fh:
        return json.load(fh)


class _Hook:
    def __init__(self, done_at=None):
        self.started = []
        self.done_at = done_at

    def start(self, t, joints):
        self.started.append(t)

    def done(self, t):
        return self.done_at is not None and t >= self.done_at


class _Net:
    def __init__(self):
        self.cmds = []
        self.tracker = types.SimpleNamespace(calls=0)
        self.plans = 0

    def command(self, twist):
        self.cmds.append(np.asarray(twist, float))


def _app(hook, t=0.6):
    return types.SimpleNamespace(ramp_hook=hook, ramp_started=False, ramp_done_ok=False, ramp_overrun=False,
                                 ramp_t_end=float('-inf'), t=t, retry_log=[], brake_hold=False, reason='')


def _obs():
    return types.SimpleNamespace(joints=np.zeros(50), rates=np.zeros(3), gyro=np.zeros(3))


def _approach(hook, t):
    """A DestApproach with only the attributes the approach walk tick reads (no simulator, no __init__)."""
    a = nav.DestApproach.__new__(nav.DestApproach)
    a.d = types.SimpleNamespace(qpos=np.array([0., 0., 0., 1., 0., 0., 0.] + [0.] * 43))
    a.job = None
    a.bias = 0.
    a.t, a.halt, a.last_seen = float(t), None, float(t)
    a.range, a.goal, a.y = 2.0, np.array([-1.0, 0.0]), 0.0
    a.retry_stage, a.seq, a.stage, a.reason = False, None, '', None
    a.info, a.retry_log, a.last_twist = {}, [], None
    a.network = _Net()
    a.window = None
    a.ramp_hook, a.brake_hold, a.ramp_started, a.ramp_done_ok, a.ramp_overrun = hook, True, False, False, False
    a.ramp_t_end, a.ramp_window_met, a.ramp_latch_retry, a.retries = float('-inf'), False, -1, 0
    a.ramp_end_logged = False
    return a


def _tick(a, t):
    a.t, a.last_seen = float(t), float(t)
    nav.DestApproach._walk(a, _obs())
    return a.last_twist


class _Flags(unittest.TestCase):
    """Saves and restores the navigation and carry flags the tests set."""
    def setUp(self):
        self._saved = (nav.RAMP_EARLY, nav.RAMP_IN_HOLD, nav.DEST_LAT_HOLD_WINDOW, cy.RAMP_IN_HOLD)
        nav.RAMP_EARLY, nav.RAMP_IN_HOLD, nav.DEST_LAT_HOLD_WINDOW, cy.RAMP_IN_HOLD = True, True, True, True

    def tearDown(self):
        nav.RAMP_EARLY, nav.RAMP_IN_HOLD, nav.DEST_LAT_HOLD_WINDOW, cy.RAMP_IN_HOLD = self._saved


class EarlyRampTests(_Flags):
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

    def test_needs_hook(self):
        app = _app(None)
        self.assertFalse(self.wait(app))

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

    def test_overrun_stands_ends_and_is_logged_once(self):
        h = _Hook(done_at=None)                          # hook fault: never done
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


class TickPathTests(_Flags):
    """The approach walk tick (navigation DestApproach._walk) with the early ramp: stand, walk, overrun, timeout extension."""

    def test_tick_stands_then_walks_after_done(self):
        a = _approach(_Hook(done_at=2.0), t=0.6)
        tw = _tick(a, 0.6)
        self.assertEqual(a.stage, 'early ramp (standing)')
        np.testing.assert_allclose(tw, [0., 0., 0.])
        _tick(a, 1.5)
        np.testing.assert_allclose(a.last_twist, [0., 0., 0.])
        tw = _tick(a, 2.1)
        self.assertEqual(a.stage, 'SONIC visual approach')
        self.assertGreater(tw[0], 0.0)                   # the walk starts only after the ramp is done
        self.assertEqual(a.reason, None)

    def test_tick_overrun_stands_and_sets_reason(self):
        a = _approach(_Hook(done_at=None), t=0.6)
        _tick(a, 0.6)
        _tick(a, 2.7)                                    # past ramp_t_end (2.1) + settle (0.5)
        np.testing.assert_allclose(a.last_twist, [0., 0., 0.])
        self.assertEqual(a.reason, 'Early ramp not done (overrun)')
        self.assertEqual(a.stage, 'early ramp (standing)')
        self.assertEqual(len(a.network.cmds), 2)

    def test_timeout_extended_while_early_ramp_runs(self):
        a = _approach(_Hook(done_at=None), t=4.5)      # ramp starts late, at 4.5 s
        _tick(a, 4.5)
        _tick(a, 6.0)                                    # past 5.6 s, inside the extended timeout (7.6 s)
        self.assertIsNone(a.reason)
        self.assertEqual(a.stage, 'early ramp (standing)')

    def test_timeout_not_extended_without_hook(self):
        a = _approach(None, t=4.5)
        _tick(a, 6.0)
        self.assertEqual(a.reason, 'Approach timeout')

    def test_timeout_not_extended_without_ramp_in_hold(self):
        nav.RAMP_IN_HOLD = False
        a = _approach(_Hook(done_at=None), t=4.5)
        _tick(a, 6.0)
        self.assertEqual(a.reason, 'Approach timeout')   # the flag without RAMP_IN_HOLD does not extend the timeout

    def test_timeout_is_5_6_with_flag_off(self):
        nav.RAMP_EARLY = False
        self.assertEqual(nav._approach_timeout_s(_app(_Hook())), 5.6)
        self.assertEqual(nav._approach_timeout_s(_app(None)), 5.6)
        a = _approach(_Hook(done_at=2.0), t=0.6)
        nav.RAMP_EARLY = False
        _tick(a, 0.6)
        self.assertEqual(a.stage, 'SONIC visual approach')   # flag off: no early stand, the walk starts at once
        self.assertGreater(a.last_twist[0], 0.0)
        self.assertEqual(a.retry_log, [])
        self.assertEqual(a.ramp_started, False)

    def test_timeout_extension_value_with_flags(self):
        self.assertEqual(nav._approach_timeout_s(_app(_Hook())), 5.6 + nav.RAMP_DUR_S + nav.RAMP_EARLY_SETTLE_S)


class LatchAndLogTests(_Flags):
    def _ramp_end_record(self):
        app = _app(_Hook(done_at=1.0), t=1.2)
        app.window = (0.03, 0.0524)
        app._window_ok = lambda yaw: True
        app.ramp_end_logged = False
        app.ramp_window_met = False
        nav._ramp_finished(app, 0.0, 'done')
        return [e for e in app.retry_log if e.get('event') == 'ramp end']

    def test_ramp_end_record_latch_is_null_under_early(self):
        rec = self._ramp_end_record()
        self.assertEqual(len(rec), 1)
        self.assertIsNone(rec[0]['latch'])               # not applicable: the window is checked at settle

    def test_ramp_end_record_latch_is_bool_flag_off(self):
        nav.RAMP_EARLY = False
        rec = self._ramp_end_record()
        self.assertIs(rec[0]['latch'], False)            # HEAD behaviour: the latch value as set

    def test_early_latch_never_set_even_when_window_met_at_ramp_start(self):
        h = _Hook(done_at=None)
        app = _app(h, t=0.6)
        app.window = (0.03, 0.0524)
        app._window_ok = lambda yaw: True
        app.retries, app.ramp_latch_retry = 0, -1
        app.brake_hold = True
        app.t = 0.6
        self.assertTrue(nav.DestApproach._ramp_gate(app, np.zeros(50), 0.0))    # the ramp runs (in-hold start if the brake came first)
        self.assertFalse(app.ramp_window_met)
        self.assertFalse(nav.DestApproach._ramp_latched(app))

    def test_latch_is_set_at_ramp_start_with_flag_off(self):
        nav.RAMP_EARLY = False
        h = _Hook(done_at=None)
        app = _app(h, t=0.6)
        app.window = (0.03, 0.0524)
        app._window_ok = lambda yaw: True
        app.retries, app.ramp_latch_retry = 0, -1
        app.brake_hold = True
        nav.DestApproach._ramp_gate(app, np.zeros(50), 0.0)
        self.assertTrue(app.ramp_window_met)

    def test_brake_gate_does_not_restart_a_finished_early_ramp(self):
        h = _Hook(done_at=1.0)
        app = _app(h, t=0.6)
        nav.DestApproach._early_ramp_wait(app, _obs())
        app.t = 1.5
        nav.DestApproach._early_ramp_wait(app, _obs())
        gate_app = types.SimpleNamespace(brake_hold=True, ramp_hook=h, ramp_started=True, ramp_done_ok=True,
                                         ramp_overrun=False, ramp_t_end=0.6 + nav.RAMP_DUR_S, t=2.0,
                                         ramp_window_met=False, ramp_latch_retry=-1, retries=0, window=None,
                                         ramp_end_logged=True, retry_log=app.retry_log)
        self.assertFalse(nav.DestApproach._ramp_gate(gate_app, np.zeros(50), 0.0))
        self.assertEqual(len(h.started), 1)


class PlaceBeginRecheckTests(_Flags):
    """place_begin_window_check (carry): policy-side recheck; inactive unless the early ramp is active and a window exists."""

    def _dest(self, ok, hook=True):
        return types.SimpleNamespace(window=(0.03, 0.0524), _window_ok=lambda yaw: ok,
                                     ramp_hook=(_Hook() if hook else None))

    def test_flag_off_inactive(self):
        nav.RAMP_EARLY = False
        self.assertIsNone(cy.place_begin_window_check(self._dest(False), 0.0))

    def test_no_hook_inactive(self):
        self.assertIsNone(cy.place_begin_window_check(self._dest(False, hook=False), 0.0))

    def test_ramp_in_hold_off_inactive(self):
        cy.RAMP_IN_HOLD = False
        self.assertIsNone(cy.place_begin_window_check(self._dest(False), 0.0))

    def test_no_window_inactive(self):
        dest = types.SimpleNamespace(window=None, _window_ok=lambda yaw: False, ramp_hook=_Hook())
        self.assertIsNone(cy.place_begin_window_check(dest, 0.0))

    def test_window_held_proceeds_with_ok_event(self):
        event, refusal = cy.place_begin_window_check(self._dest(True), 0.0)
        self.assertIsNone(refusal)
        self.assertTrue(event.endswith(': ok'))

    def test_event_reports_gate_yaw_verdict(self):
        # heading ok, gate yaw lost: the refusal follows the planning heading only; the event names the gate yaw verdict
        dest = types.SimpleNamespace(window=(0.03, 0.0524), ramp_hook=_Hook(),
                                     _window_ok=lambda yaw: abs(yaw - 0.06) < 0.0524, gate_yaw=0.4)
        event, refusal = cy.place_begin_window_check(dest, 0.06)
        self.assertIsNone(refusal)
        self.assertIn('(gate yaw window lost)', event)

    def test_window_lost_refuses_with_lost_event(self):
        event, refusal = cy.place_begin_window_check(self._dest(False), 0.0)
        self.assertIn('window lost before placement', refusal)
        self.assertTrue(event.endswith(': lost'))


class PlaceBeginRecordTests(_Flags):
    """write_place_begin_record (carry): the record the planner's inputs are logged in. Flag-off output is the HEAD record."""

    def setUp(self):
        super().setUp()
        self.dir = tempfile.mkdtemp(prefix='pb_rec_')
        self.path = os.path.join(self.dir, 'place_begin_policy.json')
        self.base = np.array([-0.45, 0.0725, 0.786, 1., 0., 0., 0.])

    def tearDown(self):
        shutil.rmtree(self.dir, ignore_errors=True)
        super().tearDown()

    def _dest(self, latched=False, ok=True, raise_latch=False, raise_win=False):
        def latch():
            if raise_latch:
                raise RuntimeError('latch')
            return latched

        def win(yaw):
            if raise_win:
                raise RuntimeError('win')
            return ok
        return types.SimpleNamespace(range=-1.2, y=0.07, window=(0.03, 0.0524), _ramp_latched=latch, _window_ok=win)

    def test_record_matches_head_fields_normal_path(self):
        cy.write_place_begin_record(self.path, self._dest(latched=True, ok=False), 'D01', self.base, 0.01, 12.345678, False)
        rec = _load(self.path)
        self.assertEqual(rec, {'t': 12.3457, 'dest_slot': 'D01', 'reestimate': False, 'heading_source': 'dock_rack_heading',
                               'base_xyz': [-0.45, 0.0725, 0.786], 'base_wxyz': [1., 0., 0., 0.], 'yaw_rad': 0.01,
                               'dest_range': -1.2, 'dest_y': 0.07, 'latched': True, 'win_now': False})

    def test_reestimate_source_labels(self):
        cy.write_place_begin_record(self.path, self._dest(), 'D01', self.base, 0.0, 1.0, True)
        self.assertEqual(_load(self.path)['heading_source'], 'reestimate_fit')
        self.assertFalse(cy.DEST_FIT_IMU_YAW)

    def test_latch_exception_is_logging_only(self):
        cy.write_place_begin_record(self.path, self._dest(raise_latch=True), 'D01', self.base, 0.0, 1.0, False)
        rec = _load(self.path)
        self.assertIsNone(rec['latched'])                # the record is still written; nothing is raised into the plan
        self.assertTrue(rec['win_now'])

    def test_window_exception_is_logging_only(self):
        cy.write_place_begin_record(self.path, self._dest(raise_win=True), 'D01', self.base, 0.0, 1.0, False)
        rec = _load(self.path)
        self.assertIsNone(rec['win_now'])

    def test_write_failure_changes_nothing(self):
        cy.write_place_begin_record(os.path.join(self.dir, 'missing', 'x.json'), self._dest(), 'D01', self.base, 0.0, 1.0, False)


class EarlyWaitRetryTests(_Flags):
    def test_early_wait_does_not_log_inhold_ramp_after_retry(self):
        h = _Hook(done_at=1.0)
        app = _app(h, t=0.6)
        app.ramp_started = True                       # the brake-time gate started the in-hold ramp
        app.ramp_early_started = False
        app.retry_log = []
        self.assertFalse(nav.DestApproach._early_ramp_wait(app, _obs()))
        self.assertEqual(app.retry_log, [])


class SourceTests(unittest.TestCase):
    def test_single_place_begin_write_and_helper_before_planner(self):
        import pathlib
        src = (pathlib.Path(__file__).resolve().parent / 'carry.py').read_text()
        self.assertEqual(src.count("os.environ.get('TRIM_PLACE_BEGIN_LOG'"), 1)
        self.assertEqual(src.count('write_place_begin_record(_pb_log'), 1)
        self.assertLess(src.index('write_place_begin_record(_pb_log'), src.index('segs, rep = tplace.plan_insert(self.root, base'))
        call = src.index('_chk = place_begin_window_check(dest, heading)')
        self.assertLess(src.index('try:', src.rindex('def _place_begin', 0, call)), call)     # inside the planner's try
        self.assertLess(call, src.index('segs, rep = tplace.plan_insert(self.root, base'))
        self.assertIn('self.events.append([round(obs.t - self.t_hold, 3), _chk[0]])', src)
        self.assertIn('return reject(_chk[1])', src)


if __name__ == '__main__':
    unittest.main()
