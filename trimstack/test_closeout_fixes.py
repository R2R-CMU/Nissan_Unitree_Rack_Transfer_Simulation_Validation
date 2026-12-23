"""Review 2026-12-22 fixes (findings 2, 6, 8). Each test fails on the code before its fix."""
import types
import unittest
from unittest import mock

import numpy as np

from trimstack import closeout as C
from trimstack import navigation as nav
from trimstack.test_closeout_seed import app_stub, frame, fake_gap


class SourceStanceBox(unittest.TestCase):
    """Finding 2: the destination band applies only to DestApproach; the source approach keeps the 0.075 m box."""

    def test_box_and_band_disagree_at_0_46(self):
        est = np.array([-0.46, 0.02, 0.765, 1, 0, 0, 0.0])      # range 0.46, lateral on the aim
        src = types.SimpleNamespace(goal=np.array([-0.38, 0.02]), y=0.02)
        with mock.patch.object(nav, 'ONE_CLOSEOUT', True), mock.patch('trimstack.approach.os.environ', {'TRIM_ONE_CLOSEOUT': '1', 'TRIM_ONE_NEW': '1'}):
            self.assertTrue(nav.S13Approach._stance_outside(src, est))          # box: 0.08 m off the goal, outside
            dst = object.__new__(nav.DestApproach)
            dst.goal = np.array([-0.38, 0.02]); dst.y = 0.02
            self.assertFalse(nav.DestApproach._stance_outside(dst, est))        # band 0.38..0.48 holds 0.46

    def test_flag_off_box_for_destination(self):
        est = np.array([-0.46, 0.02, 0.765, 1, 0, 0, 0.0])
        dst = object.__new__(nav.DestApproach)
        dst.goal = np.array([-0.38, 0.02]); dst.y = 0.02
        with mock.patch('trimstack.approach.os.environ', {'TRIM_ONE_CLOSEOUT': '0'}):
            self.assertTrue(nav.DestApproach._stance_outside(dst, est))


class DoneLateral(unittest.TestCase):
    """Finding 6: the done decision keeps the rest lateral it used, so the corridor judges the same lateral."""

    def test_done_lat_is_stored_with_done_range(self):
        st = C.CloseoutState(aim=0.43)
        st.stage = 'rest'
        st.rest_t0 = 0.0
        st.rest_frames = [(0.477, 0.002, 0.0)] * 4
        act = C.decide(st, 1.2, 0.481, 0.002, 0.0, 0.0, True, True, frame_id=9)
        self.assertEqual(act[0], 'done')
        self.assertIsNotNone(st.done_lat)
        self.assertAlmostEqual(st.done_lat, 0.002, places=6)


class RejectedFitState(unittest.TestCase):
    """Finding 8: a fit the close-out gate rejects does not move bias or last_seen."""

    def test_rejected_first_fit_keeps_bias_and_last_seen(self):
        def gap_bias(m, d, depth, last_range, bias, **kw):
            return (1.15, 0.07, -0.17, 50, {}) if abs(float(last_range) - 1.15) <= 0.23 else None
        app = app_stub(0.80)
        with mock.patch.object(nav, 'ONE_CLOSEOUT', True), mock.patch.object(nav, 'rack_front_gap', gap_bias):
            app.t = 0.1
            nav.DestApproach._visual(app, frame(1))
        self.assertFalse(app.acquired)                 # the gate did not accept the first fit
        self.assertEqual(app.bias, 0.0)                # heading unchanged
        self.assertEqual(app.last_seen, -1.0)          # not seen by an accepted fit


if __name__ == '__main__':
    unittest.main()


class LateralCheck(unittest.TestCase):
    """Lateral safety net, decision wired as log + hold: first accepted fit at 0.80 to 0.90 m, lateral 0.10 m off the aim."""

    def _tick(self, lat, rng=0.85):
        app = app_stub(0.80)
        app.reason = ''
        app.stage = 'approach'
        app.t = 5.0
        app._co_fit = dict(ok=True, rng=rng, lat=lat, frame=5.0, waist=(0.0, 0.0, 0.0), bias=0.0)
        app._co_fit_now = True
        app.halt = None
        app._co_rest_cons = C.RestConsistency()
        app.CREEP_VX = 0.28
        app._one_approach_twist = lambda yaw: np.zeros(3)
        app._one_hold_value = lambda: 0.0
        app.network = types.SimpleNamespace(heading_hold=None)
        obs = types.SimpleNamespace(rates=np.zeros(43), gyro=np.zeros(3), joints=np.zeros(43), frame_s=5.0)
        with mock.patch.object(nav, 'ONE_CLOSEOUT', True):
            nav.DestApproach._co_tick(app, obs, 0.0)
        return app

    def test_offset_at_0_8_to_0_9_is_logged_and_not_held_by_default(self):
        app = self._tick(0.12)
        self.assertFalse(app.reason.startswith('Close-out hold: lateral'), app.reason)
        self.assertEqual(app._co_lat_log['action'], 'hold')          # the decision is logged with its value

    def test_offset_at_0_8_to_0_9_holds_when_the_hold_is_switched_on(self):
        with mock.patch.object(nav, 'LATERAL_HOLD_ON', True):
            app = self._tick(0.12)
        self.assertTrue(app.reason.startswith('Close-out hold: lateral_uncorrectable'), app.reason)

    def test_centred_fit_is_not_held(self):
        app = self._tick(0.02)
        self.assertFalse(app.reason.startswith('Close-out hold: lateral'))
        self.assertEqual(app._co_lat_log['action'], 'none')

    def test_outside_the_window_is_not_checked(self):
        app = self._tick(0.12, rng=0.60)
        self.assertFalse(hasattr(app, '_co_lat_log'))


class WalkingGate(unittest.TestCase):
    """Walking gate (decided 2026-12-22): plausibility against the last accepted fit, gyro heading when a reference exists."""

    def test_plausible_step_passes(self):
        last = (10.0, 0.50, 0.02)
        self.assertTrue(C.walk_plausible(last, 10.1, 0.475, 0.03, 0.28))      # predicted 0.478

    def test_range_jump_of_70_mm_is_refused(self):
        last = (10.0, 0.50, 0.02)
        self.assertFalse(C.walk_plausible(last, 10.1, 0.478 - 0.07, 0.02, 0.28))

    def test_lateral_jump_of_50_mm_is_refused(self):
        last = (10.0, 0.50, 0.02)
        self.assertFalse(C.walk_plausible(last, 10.1, 0.478, 0.07, 0.28))

    def test_gyro_heading_beyond_3_deg_is_refused(self):
        last = (10.0, 0.50, 0.02)
        import math
        self.assertFalse(C.walk_plausible(last, 10.1, 0.478, 0.02, 0.28, bias=math.radians(4.0), gyro_ref=0.0))
        self.assertTrue(C.walk_plausible(last, 10.1, 0.478, 0.02, 0.28, bias=math.radians(2.0), gyro_ref=0.0))

    def test_no_last_fit_is_not_plausible(self):
        self.assertFalse(C.walk_plausible(None, 10.1, 0.478, 0.02, 0.28))


class WalkingGateReview(unittest.TestCase):
    """Review 2026-12-22 on the walking gate: first fit needs the strict lock; the reference expires; gyro is applied
    while walking; drift bound; NaN is refused. Each drives co_fit_accept on the Stub from test_closeout_plant."""

    def _stub(self):
        from trimstack.test_closeout_plant import Stub, obs
        s = Stub()
        return s, obs

    def test_first_walking_fit_without_lock_is_refused(self):
        s, obs = self._stub()
        s._co_speed = 0.28
        s._co_last_acc = None
        nav.co_fit_accept(s, obs(True), 0.45, 0.02)
        self.assertFalse(s._co_fit['ok'])

    def test_nan_while_walking_is_refused(self):
        s, obs = self._stub()
        s._co_speed = 0.28
        s._co_last_acc = (s.t - 0.1, 0.5, 0.02)
        nav.co_fit_accept(s, obs(True), float('nan'), 0.02)
        self.assertFalse(s._co_fit['ok'])

    def test_drift_bound_refuses_a_fit_far_from_the_strict_lock(self):
        self.assertFalse(C.walk_drift_ok((10.0, 0.50), 10.1, 0.36, 0.28))
        self.assertTrue(C.walk_drift_ok((10.0, 0.50), 10.1, 0.47, 0.28))

    def test_expired_reference_is_not_used(self):
        s, obs = self._stub()
        s._co_speed = 0.28
        s._co_last_acc = (s.t - 5.0, 0.50, 0.02)
        nav.co_fit_accept(s, obs(True), 0.10, 0.02)      # far off, but the reference is 5 s old: strict lock decides
        self.assertFalse(s._co_fit['ok'])


class WalkingFallbackReview(unittest.TestCase):
    """Re-review 2026-12-22: the strict-lock fallback while walking keeps the gyro refusal and does not move the anchor on
    refused fits."""

    def test_refused_fit_does_not_move_the_strict_anchor(self):
        from trimstack.test_closeout_plant import Stub, obs
        s = Stub(); s._co_speed = 0.28
        s._co_last_acc = None
        s._co_strict_ref = None
        nav.co_fit_accept(s, obs(True), 0.45, 0.02)
        self.assertIsNone(getattr(s, '_co_strict_ref', None))

    def test_drift_bound_expires_after_the_anchor_is_old(self):
        self.assertTrue(C.walk_drift_ok((10.0, 0.50), 12.0, 0.10, 0.28))


class NoBlindWalk(unittest.TestCase):
    """Scripted refusal run (2026-12-23): with no accepted fit the approach must not walk; it stands until no_fit."""

    def test_no_accepted_fit_means_stand_then_no_fit_hold(self):
        st = C.CloseoutState(aim=0.43)
        st.stage = 'approach'
        first = C.decide(st, 0.5, None, None, 0.0, 0.0, True, False)
        self.assertEqual(first, ('stand', None))
        later = C.decide(st, 0.5 + C.NO_FIT_HOLD_S + 0.1, None, None, 0.0, 0.0, True, False)
        self.assertEqual(later, ('hold', 'no_fit'))


class RestTimeout(unittest.TestCase):
    """A rest that keeps flickering (sway) restarts the rest timer on every quiet-to-moving change: it must still end."""

    def test_flickering_rest_holds_after_the_timeout(self):
        st = C.CloseoutState(aim=0.43)
        st.stage = 'rest'
        st.rest_entry_t = 0.0
        t, outcome = 0.0, None
        while t < C.REST_TIMEOUT_S + 1.0 and outcome is None:
            t += 0.01
            quiet = int(t / 0.15) % 2 == 0          # 150 ms quiet, 150 ms moving
            act = C.decide(st, t, 0.459, 0.02, 0.05, 0.0, quiet, True, confirmed=True)
            if act[0] in ('hold', 'done'):
                outcome = act
        # the flickers only drop frames now (2026-12-23): a constant stance inside the band decides 'done' on the first
        # quiet run after the 1 s average; a stance that never gets its frames ends at the rest timeout
        self.assertIsNotNone(outcome)
        self.assertLess(t, C.REST_TIMEOUT_S + 0.1)


class WindowedRest(unittest.TestCase):
    """Windowed rest test (2026-12-23): the instantaneous quiet was never true for 0.3 s after a brake on recorded stands."""

    def test_truth_table(self):
        self.assertTrue(C.windowed_quiet(0.10, 0.05, 0.001))
        self.assertFalse(C.windowed_quiet(0.30, 0.05, 0.001))     # legs still moving
        self.assertFalse(C.windowed_quiet(0.10, 0.20, 0.001))     # gyro still turning
        self.assertFalse(C.windowed_quiet(0.10, 0.05, 0.010))     # range still changing
        self.assertFalse(C.windowed_quiet(None, 0.05, 0.001))     # no full window yet
        self.assertFalse(C.windowed_quiet(0.10, 0.05, None))      # no range 0.5 s ago


class CoastWindow(unittest.TestCase):
    """Brake trigger aim 0.42 and the logged run-out (0.091) over the twelve named coasts (explicit runs, 2026-12-23):
    mean 0.0905, SD 0.035, worst 0.143, best 0.032. The seven-stop list quoted earlier could not be traced on disk.
    The two re-walk runs (ctl-s9205-off, ctl-s9001-fold-off) are not stops and are not in the list."""
    COASTS = [0.0475, 0.1396, 0.0905, 0.0827, 0.065, 0.1215, 0.0322, 0.0935, 0.0633, 0.0921, 0.116, 0.1426]

    def test_ten_of_twelve_end_in_the_band_at_the_goal_lateral(self):
        trig = C.brake_trigger_range(aim=C.first_aim(0.02), runout=C.RUNOUT_LOGGED_COMP_M)   # live aim at the goal lateral (0.43)
        lo, hi = C.window_band(0.02)
        ends = [trig - c for c in self.COASTS]
        inside = [e for e in ends if lo - 1e-9 <= e <= hi + 1e-9]
        self.assertEqual(len(inside), 10, ends)
        outside = sorted(e for e in ends if not (lo - 1e-9 <= e <= hi + 1e-9))
        # the longest coast (0.143 m) ends below the band; the shortest (0.032 m) ends above it (2026-12-23 live aim 0.43)
        self.assertEqual([round(e, 3) for e in outside], [round(trig - 0.1426, 3), round(trig - 0.0322, 3)])

    def test_worst_coast_is_outside_and_must_hold(self):
        # the worst recorded coast ends below the band: it must end as a clear hold (test_mission_path.RecordedSway checks it)
        trig = C.brake_trigger_range(aim=C.first_aim(0.02), runout=C.RUNOUT_LOGGED_COMP_M)   # live aim at the goal lateral (0.43)
        self.assertLess(trig - 0.1426, C.window_band(0.02)[0])


class FirstAim(unittest.TestCase):
    """The first-stop aim is the centre of the close-out band at the measured lateral, limited to 0.40 to 0.48 (2026-12-23)."""

    def test_centre_at_each_lateral(self):
        self.assertAlmostEqual(C.first_aim(-0.03), 0.48, places=6)    # band 0.46-0.50, centre 0.48
        self.assertAlmostEqual(C.first_aim(-0.008), 0.458, places=3)  # band 0.425-0.491
        self.assertAlmostEqual(C.first_aim(0.02), 0.43, places=6)     # band 0.38-0.48
        self.assertAlmostEqual(C.first_aim(0.07), 0.40, places=6)     # band 0.38-0.42, centre 0.40

    def test_missing_lateral_uses_the_goal_lateral(self):
        self.assertAlmostEqual(C.first_aim(None), 0.43, places=6)

    def test_aim_is_limited(self):
        self.assertLessEqual(C.first_aim(-0.5), C.AIM_HI_M)
        self.assertGreaterEqual(C.first_aim(0.5), C.AIM_LO_M)


class RestTimer(unittest.TestCase):
    """Rest timer from the first rest entry (2026-12-23): flickers drop frames only; a motion reset restarts it."""

    def _rest_state(self):
        st = C.CloseoutState(aim=0.43)
        st.stage = 'rest'
        st.rest_t0 = 0.0
        st.rest_entry_t = 0.0
        st.rest_range0 = 0.459
        return st

    def test_flicker_keeps_the_timer_from_entry(self):
        st = self._rest_state()
        for k in range(1, 60):                         # 0.6 s of 10 ms ticks, a flicker on every third tick
            t = k * 0.01
            C.decide(st, t, 0.459, 0.02, 0.05, 0.0, k % 3 != 0, True, confirmed=True)
        self.assertEqual(st.rest_t0, 0.0)              # never reset by a flicker
        for k in range(60, 104):                       # then quiet: five frames and 1 s from the entry
            t = k * 0.01
            act = C.decide(st, t, 0.459, 0.02, 0.05, 0.0, True, True, confirmed=True)
        self.assertEqual(act[0], 'done')

    def test_motion_reset_restarts_the_timer_at_the_next_quiet_tick(self):
        st = self._rest_state()
        C.decide(st, 0.5, 0.459, 0.02, 0.05, 0.0, True, True, confirmed=True, motion_reset=True)
        self.assertIsNone(st.rest_t0)
        C.decide(st, 0.6, 0.459, 0.02, 0.05, 0.0, True, True, confirmed=True)
        self.assertEqual(st.rest_t0, 0.6)


class RefusedFitMotion(unittest.TestCase):
    """A push or walk on a rest tick with no accepted fit restarts the rest timer (review 2026-12-23: the no-fit branch
    returned before the motion reset was read)."""

    def test_refused_fit_with_motion_restarts_the_timer(self):
        st = C.CloseoutState(aim=0.43)
        st.stage = 'rest'
        st.rest_t0 = 0.0
        st.rest_entry_t = 0.0
        st.rest_range0 = 0.46
        st.rest_frames = [(0.46, 0.02, 0.05)] * 3          # seeded: the reset must clear them
        C.decide(st, 0.5, None, None, None, 0.0, True, False, confirmed=True, motion_reset=True)
        self.assertIsNone(st.rest_t0)
        self.assertEqual(st.rest_frames, [])

    def test_refused_fit_without_motion_keeps_the_timer(self):
        st = C.CloseoutState(aim=0.43)
        st.stage = 'rest'
        st.rest_t0 = 0.0
        st.rest_entry_t = 0.0
        st.rest_range0 = 0.46
        st.rest_frames = [(0.46, 0.02, 0.05)] * 3
        C.decide(st, 0.5, None, None, None, 0.0, True, False, confirmed=True, motion_reset=False)
        self.assertEqual(st.rest_t0, 0.0)
        self.assertEqual(len(st.rest_frames), 3)


class BlindUpperBound(unittest.TestCase):
    """Walking blind longer than BLIND_UPPER_S brakes (coordinator decision 2026-12-23); shorter gaps still walk."""

    def _state(self, rng=0.90):
        st = C.CloseoutState(aim=0.43)
        st.stage = 'approach'
        st.last_valid_range = rng
        st.last_fit_t = 0.0
        return st

    def test_gap_under_bound_keeps_walking(self):
        st = self._state(1.2)
        self.assertEqual(C.decide(st, 1.5, None, None, None, 0.28, False, False, walking_speed=0.28)[0], 'walk')

    def test_gap_over_bound_brakes_and_logs_margin(self):
        st = self._state(1.2)
        act = C.decide(st, 2.2, None, None, None, 0.28, False, False, walking_speed=0.28)
        self.assertEqual(act, ('brake', None))
        self.assertEqual(st.stage, 'braking')
        self.assertTrue(any(r['kind'] == 'brake_blind_upper' and r.get('margin_ok') for r in st.log))

    def test_margin_flag_false_inside_coast_margin(self):
        st = self._state(0.9)                      # 0.9 - 0.28*2.2 = 0.284 m: inside the coast margin
        C.decide(st, 2.2, None, None, None, 0.28, False, False, walking_speed=0.28)
        self.assertTrue(any(r['kind'] == 'brake_blind_upper' and r.get('margin_ok') is False for r in st.log))
