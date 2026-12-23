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
