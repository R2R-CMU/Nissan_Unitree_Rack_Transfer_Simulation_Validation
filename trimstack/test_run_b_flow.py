"""Run B sequence (run_b_flow): planted refusals with stub planners and the drift rule. Flag default off. No clock, no truth.
Run: python -B -m trimstack.test_run_b_flow"""
import os
import unittest

from . import run_b_flow as RB


def planner_ok(state, W0):
    return {'planning_ticks': 5000, 'stage1': 'p1', 'stage2': 'p2'}


def corr_ok(paths, W, t):
    return {'planning_ticks': 300, 'path': 'c'}


REC = {'x': -0.445, 'y': -0.067, 'z': 0.0, 'yaw': 0.2356, 'attitude': 'fused', 'sigma': 0.002, 't': 30.7}
OK_DRIFT = (True, '')


def fresh(plan=planner_ok, corr=corr_ok):
    f = RB.RunBFlow(plan, corr)
    f.takeover(30.64)
    return f


def to_stage1(f):
    f.rest(30.64, 31.0, REC); f.plan(31.0, REC, None)
    return f


class RunBFlowCases(unittest.TestCase):
    def test_flag_default_off(self):
        if 'TRIM_RUN_B' not in os.environ:
            self.assertFalse(RB.FLAG)

    def test_full_sequence(self):
        f = to_stage1(fresh())
        self.assertTrue(f.image(32.0, 'W', OK_DRIFT))
        self.assertTrue(f.correct_now(32.5))
        self.assertTrue(f.entry_done(33.0))
        self.assertTrue(f.image_stop(33.5, 'W2', OK_DRIFT))
        self.assertTrue(f.correct_stop(34.0))
        self.assertEqual(f.state, 'done')

    def test_rest_missing_refuses_after_the_wait(self):
        f = fresh()
        self.assertFalse(f.rest(30.64, 31.0, None)); self.assertEqual(f.state, 'rest')
        f.rest(30.64, 30.64 + RB.REST_WAIT_TICKS / 1000.0, None)
        self.assertEqual(f.state, 'refused'); self.assertIn('rest pose missing', f.reason)

    def test_rest_record_measured_too_late_is_refused(self):
        f = fresh()
        late = dict(REC, t=30.64 + 60.0)
        self.assertFalse(f.rest(30.64, 91.0, late))
        self.assertEqual(f.state, 'refused'); self.assertIn('outside its window', f.reason)

    def test_planner_exception_not_ready(self):
        def bad(state, W0):
            raise RuntimeError('margin: joint 2')
        f = fresh(plan=bad); f.rest(30.64, 31.0, REC)
        self.assertFalse(f.plan(31.0, REC, None)); self.assertIn('planner not ready', f.reason)

    def test_planner_over_budget_not_ready(self):
        f = fresh(plan=lambda s, w: {'planning_ticks': RB.PLAN_TICKS + 1}); f.rest(30.64, 31.0, REC)
        self.assertFalse(f.plan(31.0, REC, None)); self.assertIn('planner not ready', f.reason)

    def test_planner_ticks_in_info_are_read(self):
        f = fresh(plan=lambda s, w: {'info': {'planning_ticks': 9_999_999}}); f.rest(30.64, 31.0, REC)
        self.assertFalse(f.plan(31.0, REC, None)); self.assertIn('planner not ready', f.reason)

    def test_missing_tick_count_is_refused_not_passed(self):
        f = fresh(plan=lambda s, w: {'stage1': 'p1'}); f.rest(30.64, 31.0, REC)
        self.assertFalse(f.plan(31.0, REC, None)); self.assertIn('no planning_ticks', f.reason)

    def test_w_refused_retries_once(self):
        f = to_stage1(fresh())
        self.assertFalse(f.image(32.0, None, OK_DRIFT)); self.assertEqual(f.state, 'stage1')
        self.assertTrue(f.image(32.1, 'W', OK_DRIFT))
        g = to_stage1(fresh())
        g.image(32.0, None, OK_DRIFT); g.image(32.1, None, OK_DRIFT)
        self.assertEqual(g.state, 'refused'); self.assertIn('W refused', g.reason)

    def test_drift_refusal_at_the_image(self):
        f = to_stage1(fresh())
        ok, why = RB.drift_ok(3.5, 5.0, 50.0, 'y+')
        self.assertFalse(f.image(32.0, 'W', (ok, why))); self.assertEqual(f.state, 'refused')

    def test_correction_not_ready_retries_once_then_succeeds(self):
        calls = []
        def corr(paths, W, t):
            calls.append(1)
            return {'planning_ticks': RB.CORRECT_TICKS + 1} if len(calls) == 1 else {'planning_ticks': 300}
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', OK_DRIFT)
        self.assertFalse(f.correct_now(32.5)); self.assertTrue(f.correct_now(32.6))

    def test_guard_during_entry_backs_out_once_then_second_alarm_fails(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', OK_DRIFT); f.correct_now(32.5)
        self.assertEqual(f.state, 'entry')
        self.assertTrue(f.guard(33.0, True)); self.assertEqual(f.state, 'back_out')    # back out to the waiting point
        self.assertTrue(f.guard(33.001, True)); self.assertEqual(f.state, 'back_out')  # a held alarm is not a second alarm
        self.assertTrue(f.arrived_waiting_point(33.4)); self.assertEqual(f.state, 'stage1')
        f.image(33.5, 'W', OK_DRIFT); f.correct_now(33.6)
        self.assertTrue(f.guard(33.8, True)); self.assertEqual(f.state, 'refused')    # second alarm: run failed

    def test_guard_before_the_stop_and_after_the_correction_refuse(self):
        f = to_stage1(fresh())
        self.assertFalse(f.guard(31.5, False))
        self.assertTrue(f.guard(31.6, True)); self.assertEqual(f.state, 'refused'); self.assertIn('guard alarm', f.reason)
        g = to_stage1(fresh()); g.image(32.0, 'W', OK_DRIFT); g.correct_now(32.5); g.entry_done(33.0)
        g.image_stop(33.5, 'W2', OK_DRIFT); g.correct_stop(34.0)
        self.assertTrue(g.guard(35.0, True)); self.assertEqual(g.state, 'refused')

    def test_drift_check_none_is_refused(self):
        f = to_stage1(fresh())
        self.assertFalse(f.image(32.0, 'W', None)); self.assertIn('drift check missing', f.reason)

    def test_negative_or_nan_time_refuses(self):
        self.assertFalse(RB.drift_ok(2.0, -5.0, 1.0, 'y+')[0])
        self.assertFalse(RB.drift_ok(2.0, float('nan'), 1.0, 'y+')[0])

    def test_one_second_pair_is_accepted_in_ticks(self):
        self.assertIsNotNone(RB.drift_rate(0.0, 10.0, 1.0, 11.0))

    def test_nan_record_time_refuses_by_name(self):
        f = fresh()
        self.assertFalse(f.rest(30.64, 31.0, dict(REC, t=float('nan'))))
        self.assertEqual(f.state, 'refused'); self.assertIn('outside its window', f.reason)

    def test_w_refused_retries_before_the_drift_rule_ends_the_run(self):
        f = to_stage1(fresh())
        self.assertFalse(f.image(32.0, None, (False, 'drift too large: test')))
        self.assertEqual(f.state, 'stage1')                  # the W retry comes first

    def test_stop_image_w_none_retries(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', OK_DRIFT); f.correct_now(32.5); f.entry_done(33.0)
        self.assertFalse(f.image_stop(33.5, None, OK_DRIFT)); self.assertEqual(f.state, 'stop_image')
        self.assertTrue(f.image_stop(33.6, 'W2', OK_DRIFT))

    def test_refused_is_terminal_and_keeps_the_first_reason(self):
        f = fresh(); f.rest(30.64, 91.0, dict(REC, t=95.0))      # refused: window
        first = f.reason
        self.assertFalse(f.takeover(31.0)); self.assertEqual(f.reason, first)

    def test_stop_image_needs_its_own_state(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', OK_DRIFT); f.correct_now(32.5)
        self.assertFalse(f.image_stop(33.0, 'W2', OK_DRIFT))   # entry not done yet
        self.assertEqual(f.state, 'refused')

    def test_drift_rate_needs_two_estimates_one_second_apart(self):
        self.assertIsNone(RB.drift_rate(0.0, 10.0, 1.0, 10.5))
        self.assertAlmostEqual(RB.drift_rate(0.0, 10.0, 1.4, 11.0), 1.4)

    def test_drift_planted_cases(self):
        # 1.4 mm/s with 5 s and 10 mm free margin: 7 mm + 2 mm error = 9 mm <= 10 mm: pass
        self.assertTrue(RB.drift_ok(1.4, 5.0, 10.0, 'y+')[0])
        # the same with 6 mm margin: 9 mm > 6 mm: refused
        ok, why = RB.drift_ok(1.4, 5.0, 6.0, 'y+'); self.assertFalse(ok); self.assertIn('exceeds', why)
        # 3.5 mm/s is always refused (hard cap), whatever the margin
        self.assertFalse(RB.drift_ok(3.5, 0.1, 1000.0, 'z-')[0])
        # the margin of the side that does not move is not used: a huge margin on another side does not pass
        self.assertFalse(RB.drift_ok(1.4, 5.0, 6.0, 'y-')[0])
        # unknown side, missing or non-finite inputs refuse
        self.assertFalse(RB.drift_ok(1.4, 5.0, 10.0, 'x+')[0])
        self.assertFalse(RB.drift_ok(float('nan'), 5.0, 10.0, 'y+')[0])
        self.assertFalse(RB.drift_ok(None, 5.0, 10.0, 'y+')[0])


if __name__ == '__main__':
    unittest.main()
