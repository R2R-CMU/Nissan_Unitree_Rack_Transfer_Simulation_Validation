"""No-physics tests of the continuation rule (TRIM_TRANSIT_CONTINUE): the pure decisions, the burst length, and the executor
(Mission._advance) driven by a stub skill. No simulator is started."""
import unittest
from unittest import mock
import numpy as np
from trimstack import navigation as nav


class ContDecision(unittest.TestCase):
    def test_floor_stop_with_legs_left_continues(self):
        self.assertEqual(nav.cont_decision('lat_hold', True, 'hard', True, 5.0, 0), 'continue')

    def test_floor_stop_after_two_continuations_is_exhausted(self):
        self.assertEqual(nav.cont_decision('lat_hold', True, 'hard', True, 5.0, nav.CONT_MAX), 'exhausted')

    def test_failed_burst_drops_the_plan(self):
        self.assertEqual(nav.cont_decision('range_back', False, None, True, 0., 1), 'regain_fail')

    def test_burst_done_is_no_action(self):
        self.assertIsNone(nav.cont_decision('range_back', True, None, True, 0., 1))

    def test_target_reached_or_time_done_is_no_action(self):
        self.assertIsNone(nav.cont_decision('lat_hold', True, 'hard', False, 5.0, 0))
        self.assertIsNone(nav.cont_decision('lat_hold', True, 'hard', True, 0.3, 0))

    def test_not_settled_or_other_cause_is_not_continued(self):
        self.assertIsNone(nav.cont_decision('lat_hold', False, 'hard', True, 5.0, 0))
        self.assertIsNone(nav.cont_decision('lat_hold', True, None, True, 5.0, 0))


class BurstCheck(unittest.TestCase):
    def test_band_and_bursts(self):
        self.assertEqual(nav.burst_decision(0.55, 1), 'overshoot')
        self.assertEqual(nav.burst_decision(0.54, 1), 'accept')
        self.assertEqual(nav.burst_decision(0.48, 1), 'accept')
        self.assertEqual(nav.burst_decision(0.44, 1), 'accept')
        self.assertEqual(nav.burst_decision(0.43, 0), 'again')
        self.assertEqual(nav.burst_decision(0.43, 1), 'again')
        self.assertEqual(nav.burst_decision(0.43, nav.CONT_BURST_MAX), 'fail')

    def test_burst_length_from_the_deficit(self):
        self.assertEqual(nav.range_back_duration(0.0), 0.0)
        self.assertGreater(nav.range_back_duration(0.12), nav.range_back_duration(0.04))
        self.assertLessEqual(nav.range_back_duration(0.5), nav.RANGE_BACK_CAP_S)


class _Skill:
    """Minimal skill stub: the executor reads p, mode and result and calls the primitives below."""
    def __init__(self, r):
        self.p = np.array([-float(r), 0.])
        self.mode = 'moving'
        self.result = None
        self.cont_n = 0
        self.calls = []
        self.last_range = 0.9
        self.yaw_u = 0.
        self.m = None
        self.job = None
        self.arm_idx = []

    def range_back(self, seconds):
        self.calls.append(('range_back', round(seconds, 3)))

    def lat_hold(self, speed, seconds, y_stop, floor=None):
        self.calls.append(('lat_hold', speed, seconds))

    def walk_hold(self, *a, **k):
        self.calls.append(('walk_hold',))


def _mission(skill):
    m = nav.Mission.__new__(nav.Mission)
    m.skill, m.plan, m.act, m.results, m.stage = skill, [], None, [], 'run'
    m.ms, m.check, m.vis_to_active, m.turn_timeout_accept = 0, None, False, False
    m.leg_item, m.item_joints, m.events = None, None, []
    return m


class ExecutorBurst(unittest.TestCase):
    def test_check_in_band_accepts_and_the_plan_goes_on(self):
        m = _mission(_Skill(0.48))
        m.plan = [('range_check', 1), ('lat_hold', -0.4, 8.0, 0.06)]
        m.act = None
        m._advance({}, np.zeros(43))
        self.assertEqual(m.results[-1]['reason'], 'accept')
        self.assertNotEqual(m.stage, 'failed')
        self.assertEqual(m.plan, [('lat_hold', -0.4, 8.0, 0.06)])
        self.assertEqual(m.act, ('instant',))

    def test_check_below_band_inserts_one_more_burst(self):
        m = _mission(_Skill(0.43))
        m.plan = [('range_check', 1), ('lat_hold', -0.4, 8.0, 0.06)]
        m.act = None
        m._advance({}, np.zeros(43))
        self.assertEqual(m.plan[0], ('range_burst', 2))
        self.assertEqual(m.plan[2], ('range_check', 2))
        self.assertEqual(m.results[-1]['reason'], 'again')

    def test_check_above_band_fails_and_drops_the_plan(self):
        m = _mission(_Skill(0.56))
        m.plan = [('range_check', 1), ('lat_hold', -0.4, 8.0, 0.06)]
        m.act = None
        m._advance({}, np.zeros(43))
        self.assertEqual(m.stage, 'failed')
        self.assertEqual(m.plan, [])
        self.assertEqual(m.results[-1]['reason'], 'overshoot')

    def test_floor_stop_inserts_stand_burst_check_then_the_rest_of_the_leg(self):
        skill = _Skill(0.37)
        skill.mode = 'done'
        skill.result = dict(kind='lat_hold', ok=True, reason='settled', yaw_rad=0., forward_m=0., lateral_m=-0.5,
                            duration_s=3.9, cause='hard', cause_t=3.5)
        skill.p = np.array([-0.37, 0.63])
        m = _mission(skill)
        m.act = ('walk_hold',)
        m.leg_item = ('lat_hold', -0.4, 12.0, 0.06, 0.40)
        with mock.patch.object(nav, 'CONTINUE', True):
            m._advance({}, np.zeros(43))
        self.assertEqual(m.act[0], 'stand')                    # the first stand is the current act
        kinds = [it[0] for it in m.plan]
        self.assertEqual(kinds, ['range_burst', 'stand', 'range_check', 'lat_hold'])
        self.assertAlmostEqual(m.plan[-1][2], 12.0 - 3.5)      # remaining time counts from the floor stop
        self.assertEqual(skill.cont_n, 1)

    def test_burst_item_dispatches_a_timed_backward_burst(self):
        skill = _Skill(0.37)
        m = _mission(skill)
        m.plan = [('range_burst', 1)]
        m.act = None
        m._advance({}, np.zeros(43))
        self.assertEqual(skill.calls[-1][0], 'range_back')
        self.assertGreater(skill.calls[-1][1], 0.0)
        self.assertLessEqual(skill.calls[-1][1], nav.RANGE_BACK_CAP_S)


class ExecutorFailures(unittest.TestCase):
    def test_overshoot_writes_a_reason_into_the_status(self):
        m = _mission(_Skill(0.56))
        m.plan = [('range_check', 1), ('lat_hold', -0.4, 8.0, 0.06)]
        m.act = None
        st = {}
        m._advance(st, np.zeros(43))
        self.assertEqual(m.stage, 'failed')
        self.assertEqual(st.get('reason'), 'range_check: overshoot')
        self.assertEqual(m.results[-1]['duration_s'], 0.0)     # evaluator keys present on check records
        self.assertIn('yaw_rad', m.results[-1])

    def test_failed_backward_burst_fails_the_stage_with_the_reason(self):
        skill = _Skill(0.37)
        skill.mode = 'failed'
        skill.result = dict(kind='range_back', ok=False, reason='move timeout', yaw_rad=0., forward_m=0., lateral_m=0.,
                            duration_s=6.0)
        m = _mission(skill)
        m.act = ('walk_hold',)
        m.plan = [('stand', 1.0), ('lat_hold', -0.4, 8.0, 0.06)]
        st = {}
        with mock.patch.object(nav, 'CONTINUE', True):
            m._advance(st, np.zeros(43))
        self.assertEqual(m.stage, 'failed')
        self.assertEqual(m.plan, [])
        self.assertTrue(m.results[-1]['reason'].startswith('range not regained (move timeout)'))

    def test_floor_above_the_accept_band_is_refused(self):
        skill = _Skill(0.37)
        skill.mode = 'done'
        skill.result = dict(kind='lat_hold', ok=True, reason='settled', yaw_rad=0., forward_m=0., lateral_m=-0.5,
                            duration_s=3.9, cause='hard', cause_t=3.5)
        skill.p = np.array([-0.37, 0.63])
        m = _mission(skill)
        m.act = ('walk_hold',)
        m.leg_item = ('lat_hold', -0.4, 12.0, 0.06, 0.50)     # a floor of 0.50 leaves no room for the band (0.44 to 0.54)
        with mock.patch.object(nav, 'CONTINUE', True):
            m._advance({}, np.zeros(43))
        self.assertEqual(m.stage, 'failed')
        self.assertEqual(m.results[-1]['reason'], 'floor above the accept band')
        self.assertEqual(skill.cont_n, 0)


class Defaults(unittest.TestCase):
    def test_defaults_off(self):
        self.assertFalse(nav.CONTINUE)
        self.assertFalse(nav.HEADING0)
        self.assertEqual(nav.CONT_MAX, 2)
        self.assertEqual(nav.CONT_BURST_MAX, 2)


class TrimRest(unittest.TestCase):
    """TRIM_TRANSIT_TRIM rest check. Range values: coordinator table (+4 s after the leg), not yet +1 s odometry from the recordings."""
    def test_decision_table(self):
        self.assertEqual(nav.trim_decision(0.45, 0), 'none')
        self.assertEqual(nav.trim_decision(0.41, 0), 'none')
        self.assertEqual(nav.trim_decision(0.55, 0), 'move')
        self.assertEqual(nav.trim_decision(0.35, 0), 'move')
        self.assertEqual(nav.trim_decision(0.44, 1), 'accept')
        self.assertEqual(nav.trim_decision(0.53, 1), 'move')
        self.assertEqual(nav.trim_decision(0.53, 2), 'fail')
        self.assertEqual(nav.trim_decision(0.30, 2), 'fail')

    def test_sign_and_recorded_cases(self):
        self.assertEqual(nav.trim_sign(0.568, 0), 1)     # 9340: forward
        self.assertEqual(nav.trim_sign(0.520, 0), 1)     # 9314: forward
        self.assertEqual(nav.trim_sign(0.587, 0), 1)     # seed 9 continuation rest: forward
        self.assertEqual(nav.trim_sign(0.36, 0), -1)     # run 11 (0.36-0.37): backward
        self.assertEqual(nav.trim_decision(0.46, 0), 'none')   # walk with no trim

    def test_move_seconds(self):
        self.assertAlmostEqual(nav.trim_move_seconds(0.568, 1), (0.568 - nav.TRIM_FWD_TARGET) / nav.TRIM_FWD_RATE, places=6)
        self.assertAlmostEqual(nav.trim_move_seconds(0.36, -1), nav.TRIM_BACK_T0 + 0.09 / nav.TRIM_BACK_A, places=6)
        self.assertEqual(nav.trim_move_seconds(-2.0, -1), nav.TRIM_CAP_S)   # 2.45 m at 0.113 m/s is capped at 6 s
        self.assertAlmostEqual(nav.trim_move_seconds(0.652, -1, nav.TRIM_REGAIN_M), 0.0)


class ExecutorTrim(unittest.TestCase):
    def test_forward_move_then_settle_then_recheck(self):
        m = _mission(_Skill(0.568))
        m.plan = [('range_trim', 0)]
        m.act = None
        m._advance({}, np.zeros(43))
        self.assertEqual(m.results[-1]['kind'], 'range_trim')
        self.assertEqual(m.results[-1]['reason'], 'move')
        self.assertEqual(m.plan[0][:2], ('trim_move', 1))
        self.assertEqual(m.plan[2], ('range_trim', 1))

    def test_fail_after_two_bursts(self):
        m = _mission(_Skill(0.53))
        m.plan = [('range_trim', 2)]
        m.act = None
        m._advance({}, np.zeros(43))
        self.assertEqual(m.stage, 'failed')
        self.assertEqual(m.plan, [])

    def test_last_leg_inserts_rest_and_check_only_with_flag(self):
        for flag in (False, True):
            with mock.patch.object(nav, 'TRIM', flag):
                sk = _Skill(0.50)
                sk.mode = 'done'
                sk.result = dict(kind='lat_hold', ok=True, reason='settled', yaw_rad=0., forward_m=0.1, lateral_m=-0.4,
                                 duration_s=8.0)
                m = _mission(sk)
                m.leg_item = ('lat_hold', -0.4, 8.0, 0.06, 0.40)
                m.act = ('walk_hold',)
                m._advance({}, np.zeros(43))
                if flag:
                    self.assertEqual(m.act[0], 'stand')
                    self.assertEqual(m.act[2], nav.TRIM_REST_S)   # the rest runs first (popped on this tick)
                    self.assertEqual(m.plan, [('range_trim', 0)])
                else:
                    self.assertEqual(m.plan, [])

    def test_default_off(self):
        self.assertFalse(nav.TRIM)


class TrimEstimate(unittest.TestCase):
    """Range estimate after a regain burst and the continued leg, on the two v5 runs (truth from the logs, evaluation only)."""
    def test_recorded_runs_within_0p03(self):
        # 9339: pre-burst odometry 0.362, commanded burst 2.56 s, continued leg range decrease +0.130 (policy), truth rest 0.510
        self.assertAlmostEqual(nav.trim_estimate(0.362, 2.56, 0.130), 0.362 + 0.202 * (2.56 - 1.272) - 0.130, places=6)
        self.assertLess(abs(nav.trim_estimate(0.362, 2.56, 0.130) - 0.510), 0.031)
        # seed 9: pre-burst 0.343, commanded burst 3.06 s, leg range decrease +0.094, truth rest 0.586
        self.assertLess(abs(nav.trim_estimate(0.343, 3.06, 0.094) - 0.586), 0.031)
        self.assertLess(abs(nav.trim_estimate(0.362, 2.56, 0.130) - 0.510), 0.031)

    def test_leg_world_dx(self):
        self.assertAlmostEqual(nav.leg_world_dx(0.05, 0.0, 0.0), 0.05)
        self.assertAlmostEqual(nav.leg_world_dx(0.034, -0.556, np.radians(10.0)), 0.130, places=2)


class RangeHold(unittest.TestCase):
    def test_defaults_off(self):
        self.assertFalse(nav.RANGE_HOLD)
        self.assertFalse(nav.STAND_HEAD0)
        self.assertFalse(hasattr(nav, 'OUT_MPS'))

    def test_command_bounds_and_inward_rule(self):
        self.assertAlmostEqual(nav.range_hold_vx(0.60), 0.10)        # 0.8 * 0.14 = 0.112, clipped to 0.10
        self.assertAlmostEqual(nav.range_hold_vx(0.50), 0.8 * 0.04)  # above 0.48: inward allowed
        self.assertEqual(nav.range_hold_vx(0.47), 0.0)               # below 0.48 no inward command
        self.assertLess(nav.range_hold_vx(0.40), 0.0)                # outward when too close (command negative)
        self.assertAlmostEqual(nav.range_hold_vx(0.20), -0.10)       # clipped

    def test_closed_loop_with_lag_settles_without_swinging(self):
        """Delayed loop: realised speed 1.85 x command, lag 0.2 s, dt 0.02 s. Starts at 0.60 and must settle inside 0.47-0.48."""
        dt, n, d = 0.02, 600, 10
        r = np.zeros(n); r[0] = 0.60; cmd = np.zeros(n)
        for i in range(n - 1):
            v = nav.range_hold_vx(r[i]); cmd[i] = v
            vd = cmd[i - d] if i - d >= 0 else 0.
            r[i + 1] = r[i] - 1.85 * vd * dt
        self.assertLess(abs(r[-1] - 0.475), 0.01)
        self.assertLessEqual(np.max(r[300:]) - np.min(r[300:]), 0.02)   # no oscillation once settled


class StopHold(unittest.TestCase):
    def test_window_after_stop_command(self):
        with mock.patch.object(nav, 'HOLD_AFTER_STOP', True), mock.patch.object(nav, 'RANGE_HOLD', True), \
                mock.patch.object(nav, 'HOLD_AFTER_STOP_S', 1.0):
            self.assertAlmostEqual(nav.stop_hold_vx(0.60, 0.5), 0.10)
            self.assertEqual(nav.stop_hold_vx(0.60, 1.0), 0.0)
        with mock.patch.object(nav, 'HOLD_AFTER_STOP', False):
            self.assertEqual(nav.stop_hold_vx(0.60, 0.5), 0.0)



class RackFrameTest(unittest.TestCase):
    def test_rack_to_body_sign(self):
        # coordinator's check: yaw +10 deg, vy_rack -0.4 gives vx_b = -0.069
        vx, vy = nav.rack_to_body(0.0, -0.4, np.radians(10.0))
        self.assertAlmostEqual(vx, -0.069, places=3)
        self.assertAlmostEqual(vy, -0.4 * np.cos(np.radians(10.0)), places=6)

    def test_rack_to_body_identity_at_zero_yaw(self):
        self.assertEqual(nav.rack_to_body(0.12, -0.4, 0.0), (0.12, -0.4))

    def test_stop_hold_rotated_only_with_flag(self):
        old = (nav.RACK_FRAME, nav.HOLD_AFTER_STOP, nav.RANGE_HOLD)
        try:
            nav.RACK_FRAME, nav.HOLD_AFTER_STOP, nav.RANGE_HOLD = False, False, True
            self.assertEqual(nav.stop_hold_vx(0.6, 0.5, np.radians(10)), 0.0)
            nav.RACK_FRAME = True
            v_rack = nav.range_hold_vx(0.6)
            self.assertAlmostEqual(nav.stop_hold_vx(0.6, 0.5, np.radians(10)), v_rack * np.cos(np.radians(10)), places=9)
            self.assertEqual(nav.stop_hold_vx(0.6, 2.2, np.radians(10)), 0.0)   # after the 2.1 s window
        finally:
            nav.RACK_FRAME, nav.HOLD_AFTER_STOP, nav.RANGE_HOLD = old


class StopFloorTest(unittest.TestCase):
    def test_stop_window_never_zero_in_band(self):
        old = (nav.RACK_FRAME, nav.HOLD_AFTER_STOP, nav.RANGE_HOLD)
        try:
            nav.RACK_FRAME, nav.HOLD_AFTER_STOP, nav.RANGE_HOLD = True, False, True
            self.assertAlmostEqual(nav.stop_hold_vx(0.47, 0.5, 0.0), nav.STOP_FLOOR_VX, places=9)
            self.assertAlmostEqual(nav.stop_hold_vx(0.36, 0.5, 0.0), -nav.STOP_FLOOR_VX, places=9)
            self.assertEqual(nav.stop_hold_vx(0.47, 2.5, 0.0), 0.0)
        finally:
            nav.RACK_FRAME, nav.HOLD_AFTER_STOP, nav.RANGE_HOLD = old


if __name__ == '__main__':
    unittest.main()
