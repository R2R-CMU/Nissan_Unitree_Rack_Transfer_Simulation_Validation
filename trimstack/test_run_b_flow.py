"""Run B sequence (run_b_flow): planted refusals with stub planners and the fixed worst-case drift rule. Flag default off.
No clock, no truth. Run: python -B -m trimstack.test_run_b_flow"""
import os
import unittest

from . import run_b_flow as RB


def planner_ok(state, W0):
    return {'planning_ticks': 5000, 'nominal': 'N', 'pelvis_pos': [0.0, 0.0, 0.0], 'pelvis_quat': [1.0, 0.0, 0.0, 0.0]}


def corr_ok(paths, shift, W, t, leg=1, q_now=None, t_start=None):
    if t_start is not None:
        CALLS_T_START.append(t_start)
    # raw distances; end of the stop 4.0 s from t_image + 0.5 s wrist slot = 4.5 s: part needs 2*4.5 + 2 + 3 = 14 mm raw; hand needs 7 mm raw (2 + 5)
    # leg 1: stop reached at 1.5 s from the image, end of the 2.5 s stop at 4.0 s (the planner counts the hold)
    return {'planning_ticks': 300, 'path': 'c', 't_to_x0_s': 1.5 if leg == 1 else None, 't_to_stop_s': 1.5 if leg == 1 else 4.0,
            't_to_stop_end_s': 4.0,
            'margins_mm': {'part_y+': 14.0, 'part_y-': 14.0, 'part_z-': 14.0, 'hand': 7.0}}


REC = {'x': -0.445, 'y': -0.067, 'z': 0.0, 'yaw': 0.2356, 'attitude': 'fused', 'sigma': 0.002, 't': 30.7}


CALLS_T_START = []
NO_BODY = (1e-17,) * 3                       # above zero as the setting must be, too small to change a sum: the older cases stand exactly on the limit
TWO = dict(a_mm=2.0, b_mm_s=2.0, body_mm=(NO_BODY, NO_BODY), lag_mm=NO_BODY)      # the numbers up to run r2


def Flow(*a, **k):
    return RB.RunBFlow(*a, **dict(dict(drift=TWO), **k))


def drift_ok(t, d, side, a=2.0, b=2.0, body=0.0):
    return RB.drift_ok(t, d, side, a, b, body)


SH = [0.0] * 6                               # base shift of each image in the tests


def fresh(plan=planner_ok, corr=corr_ok, table_from='nominal'):
    f = Flow(plan, corr, table_from=table_from)
    f.base_shift = [0.0] * 6                 # set by the caller from the rest record (labelled in the driver)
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
        self.assertTrue(f.image(32.0, 'W', SH))
        self.assertTrue(f.correct_now(32.0))
        self.assertTrue(f.entry_done(33.0)); f.set_stop_joints([0.0] * 8)
        self.assertTrue(f.image_stop(33.5, 'W2', SH))
        self.assertTrue(f.correct_stop(33.5))
        self.assertEqual(f.state, 'done')

    def test_rest_missing_refuses_after_the_wait(self):
        f = fresh()
        self.assertFalse(f.rest(30.64, 31.0, None)); self.assertEqual(f.state, 'rest')
        f.rest(30.64, 30.64 + RB.REST_WAIT_TICKS / 1000.0, None)
        self.assertEqual(f.state, 'refused'); self.assertIn('rest pose missing', f.reason)

    def test_rest_record_measured_too_late_is_refused(self):
        f = fresh()
        self.assertFalse(f.rest(30.64, 91.0, dict(REC, t=30.64 + 60.0)))
        self.assertEqual(f.state, 'refused'); self.assertIn('outside its window', f.reason)

    def test_nan_record_time_refuses_by_name(self):
        f = fresh()
        self.assertFalse(f.rest(30.64, 31.0, dict(REC, t=float('nan'))))
        self.assertEqual(f.state, 'refused'); self.assertIn('outside its window', f.reason)

    def test_planner_exception_not_ready(self):
        def bad(state, W0):
            raise RuntimeError('margin: joint 2')
        f = fresh(plan=bad); f.rest(30.64, 31.0, REC)
        self.assertFalse(f.plan(31.0, REC, None)); self.assertIn('planner not ready', f.reason)

    def test_planner_over_budget_not_ready(self):
        f = fresh(plan=lambda s, w: {'planning_ticks': RB.PLAN_TICKS + 1, 'pelvis_pos': [0, 0, 0], 'pelvis_quat': [1, 0, 0, 0]}); f.rest(30.64, 31.0, REC)
        self.assertFalse(f.plan(31.0, REC, None)); self.assertIn('ticks of', f.reason)

    def test_planner_ticks_in_info_are_read(self):
        f = fresh(plan=lambda s, w: {'info': {'planning_ticks': 9_999_999}, 'pelvis_pos': [0, 0, 0], 'pelvis_quat': [1, 0, 0, 0]}); f.rest(30.64, 31.0, REC)
        self.assertFalse(f.plan(31.0, REC, None)); self.assertIn('ticks of', f.reason)

    def test_missing_tick_count_is_refused_not_passed(self):
        f = fresh(plan=lambda s, w: {'stage1': 'p1', 'pelvis_pos': [0, 0, 0], 'pelvis_quat': [1, 0, 0, 0]}); f.rest(30.64, 31.0, REC)
        self.assertFalse(f.plan(31.0, REC, None)); self.assertIn('no planning_ticks', f.reason)

    def test_w_refused_retries_once(self):
        f = to_stage1(fresh())
        self.assertFalse(f.image(32.0, None, SH)); self.assertEqual(f.state, 'stage1')
        self.assertTrue(f.image(32.1, 'W', SH))
        g = to_stage1(fresh())
        g.image(32.0, None, SH); g.image(32.1, None, SH)
        self.assertEqual(g.state, 'refused'); self.assertIn('W refused', g.reason)

    def test_planner_exception_is_refused_by_name(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            raise RuntimeError('solver busy')
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.0)); self.assertEqual(f.state, 'refused')
        self.assertIn('RuntimeError', f.reason)

    def test_keyerror_from_the_planner_is_refused_by_name(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            raise KeyError('pelvis_pos')
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.0)); self.assertIn('KeyError', f.reason)

    def test_each_image_carries_its_own_base_shift(self):
        seen = []
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            seen.append(list(shift)); return corr_ok(paths, shift, W, t, leg)
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', [0.001, 0, 0, 0, 0, 0]); f.correct_now(32.0)
        f.entry_done(33.0); f.set_stop_joints([0.0] * 8); f.image_stop(33.5, 'W2', [0.005, 0, 0, 0, 0, 0]); f.correct_stop(33.5)
        self.assertEqual(seen[0][0], 0.001); self.assertEqual(seen[1][0], 0.005)

    def test_image_without_base_shift_refused(self):
        f = to_stage1(fresh()); self.assertFalse(f.image(32.0, 'W', None)); self.assertIn('base_shift', f.reason)

    def test_bad_pelvis_values_refused(self):
        bad = fresh(plan=lambda s, w: {'planning_ticks': 5, 'nominal': 'N', 'pelvis_pos': [0, 0], 'pelvis_quat': [1, 0, 0, 0]})
        bad.rest(30.64, 31.0, REC); self.assertFalse(bad.plan(31.0, REC, None))
        zero = fresh(plan=lambda s, w: {'planning_ticks': 5, 'nominal': 'N', 'pelvis_pos': [0, 0, 0], 'pelvis_quat': [0, 0, 0, 0]})
        zero.rest(30.64, 31.0, REC); self.assertFalse(zero.plan(31.0, REC, None))

    def test_text_stop_joints_refused_by_name(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.correct_now(32.0); f.entry_done(33.0)
        f.set_stop_joints(['a'] * 8); f.image_stop(33.5, 'W2', SH)
        self.assertFalse(f.correct_stop(33.5)); self.assertIn('q_now', f.reason)

    def test_numpy_stop_joints_are_copied(self):
        import numpy as np
        buf = np.array([0.1] * 8)
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.correct_now(32.0); f.entry_done(33.0)
        f.set_stop_joints(buf); buf[0] = 9.0
        self.assertEqual(f.q_stop[0], 0.1)

    def test_correction_slot_is_fixed_whatever_the_wall_time(self):
        def slow(paths, shift, W, t, leg=1, q_now=None, **kw):
            return dict(corr_ok(paths, shift, W, t, leg), planning_ticks=1400)
        f = to_stage1(fresh(corr=slow)); f.image(32.0, 'W', SH)
        self.assertTrue(f.correct_now(32.0))                       # no refusal on wall time
        self.assertEqual(f.wall_flags, [('correct', 1400.0)])       # logged as over 1000 ms on this machine
        self.assertAlmostEqual(f.log[-1][2], 32.0 + RB.CORRECT_TICKS / RB.TICK_HZ)

    def test_rule_broken_after_correction_is_terminal(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            raise RB.PathRefusal('margin', ('joint 2', 'limit'))
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.0)); self.assertEqual(f.state, 'refused')
        self.assertIn('rule broken', f.reason)

    def test_drift_rule_refuses_a_part_side_short_of_the_worst_case(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            m = dict(corr_ok(paths, shift, W, t, leg)['margins_mm']); m['part_y-'] = 13.9
            return dict(corr_ok(paths, shift, W, t, leg), margins_mm=m)
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.0)); self.assertEqual((f.state, f.log[-1][:2]), ('stage1', ('retry', 'correct')))      # one new picture
        self.assertIsNone(f.correct_result); self.assertFalse(f.correct_now(32.0)); self.assertEqual(f.state, 'refused')           # nothing goes on without it
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH); f.correct_now(32.0); f.image(34.0, 'W', SH)
        self.assertFalse(f.correct_now(34.0)); self.assertEqual(f.state, 'refused')
        self.assertIn('part_y-', f.reason); self.assertIn('after the one new picture', f.reason)

    def test_drift_rule_passes_at_the_limit_on_every_key(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH)
        self.assertTrue(f.correct_now(32.0))

    def test_hand_side_short_refuses(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            m = dict(corr_ok(paths, shift, W, t, leg)['margins_mm']); m['hand'] = 6.9
            return dict(corr_ok(paths, shift, W, t, leg), margins_mm=m)
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.0)); f.image(34.0, 'W', SH); self.assertFalse(f.correct_now(34.0)); self.assertIn('hand', f.reason)

    def test_missing_margin_key_refuses(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            m = dict(corr_ok(paths, shift, W, t, leg)['margins_mm']); m.pop('part_z-')
            return dict(corr_ok(paths, shift, W, t, leg), margins_mm=m)
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.0)); self.assertIn('part_z-', f.reason)

    def test_table_from_corrected_is_refused_no_partial_rebuild(self):
        f = fresh(table_from='corrected')
        self.assertEqual(f.state, 'refused'); self.assertIn('no partial rebuild', f.reason)
        self.assertFalse(f.takeover(30.7)); self.assertIn('no partial rebuild', f.reason)

    def test_table_from_unknown_refused(self):
        f = fresh(table_from='partial')
        self.assertEqual(f.state, 'refused')

    def test_guard_during_entry_backs_out_once_then_second_alarm_fails(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.correct_now(32.0)
        self.assertEqual(f.state, 'entry')
        self.assertTrue(f.guard(33.0, True)); self.assertEqual(f.state, 'back_out')
        self.assertTrue(f.guard(33.001, True)); self.assertEqual(f.state, 'back_out')
        self.assertTrue(f.arrived_waiting_point(33.4)); self.assertEqual(f.state, 'stage1')
        f.image(33.5, 'W', SH); f.correct_now(33.5)
        self.assertTrue(f.guard(33.8, True)); self.assertEqual(f.state, 'refused')

    def test_guard_before_the_stop_and_after_the_correction_refuse(self):
        f = to_stage1(fresh())
        self.assertFalse(f.guard(31.5, False))
        self.assertTrue(f.guard(31.6, True)); self.assertEqual(f.state, 'refused'); self.assertIn('guard alarm', f.reason)
        g = to_stage1(fresh()); g.image(32.0, 'W', SH); g.correct_now(32.0); g.entry_done(33.0); g.set_stop_joints([0.0] * 8)
        g.image_stop(33.5, 'W2', SH); g.correct_stop(33.5)
        self.assertTrue(g.guard(35.0, True)); self.assertEqual(g.state, 'refused')

    def test_stop_image_w_none_retries(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.correct_now(32.0); f.entry_done(33.0); f.set_stop_joints([0.0] * 8)
        self.assertFalse(f.image_stop(33.5, None, SH)); self.assertEqual(f.state, 'stop_image')
        self.assertTrue(f.image_stop(33.6, 'W2', SH))

    def test_stop_image_needs_its_own_state(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.correct_now(32.0)
        self.assertFalse(f.image_stop(33.0, 'W2', SH))
        self.assertEqual(f.state, 'refused')

    def test_leg2_gets_the_nominal_leg2_path_and_a_5mm_shift_moves_it_once(self):
        seen = []
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            seen.append(paths)
            return dict(corr_ok(paths, shift, W, t, leg), path=(paths, tuple(shift)))
        f = to_stage1(fresh(corr=corr)); f.base_shift = [0.0, 0.005, 0.0, 0.0, 0.0, 0.0]   # planted: 5 mm in y
        f.image(32.0, 'W', SH); f.correct_now(32.0); f.entry_done(33.0); f.set_stop_joints([0.0] * 8)
        f.image_stop(33.5, 'W2', SH); f.correct_stop(33.5)
        self.assertEqual([p['nominal'] for p in seen], ['N', 'N'])   # the same nominal dict, leg 1 then leg 2
        self.assertEqual(f.corrected_stop['path'][1], tuple(f.base_shift))   # applied once: the shift is 5 mm, not 10

    def test_waist_roll_column_passes_through_opaque(self):
        seen = []
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            seen.append(len(paths)); return corr_ok(paths, shift, W, t, leg)
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertTrue(f.correct_now(32.0)); self.assertEqual(f.state, 'entry')

    def test_missing_stop_joints_refused_by_name(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH)
        f.correct_now(32.0); f.entry_done(33.0); f.image_stop(33.5, 'W2', SH)
        self.assertFalse(f.correct_stop(33.5)); self.assertIn('q_now', f.reason)

    def test_leg2_first_row_is_the_last_commanded_row(self):
        seen = []
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            seen.append(q_now); return corr_ok(paths, shift, W, t, leg)
        f = to_stage1(fresh(corr=corr))
        f.image(32.0, 'W', SH); f.correct_now(32.0); f.entry_done(33.0); f.set_stop_joints([0.1] * 8); f.image_stop(33.5, 'W2', SH); f.correct_stop(33.5)
        self.assertEqual(seen[1], [0.1] * 8)

    def test_rest_gate_not_measured_refuses_by_name(self):
        class G:
            reason = 'odometry_lateral'
            def step(self, *a, **k):
                return 'not measured'
        f = fresh()
        self.assertFalse(RB.feed_rest(f, G(), 31.0, None, None, None))
        self.assertEqual(f.state, 'refused'); self.assertIn('odometry_lateral', f.reason)

    def test_rest_gate_record_is_accepted_inside_the_window(self):
        class G:
            reason = 'accepted'
            def step(self, *a, **k):
                return dict(REC, t=31.0)
        f = fresh()
        self.assertTrue(RB.feed_rest(f, G(), 31.0, None, None, None)); self.assertEqual(f.state, 'plan')

    def test_stub_has_the_agreed_signature(self):
        out = RB.stage2_stub_correct(None, None, 'W', 1.0)
        for k in ('path', 'planning_ticks', 't_to_x0_s', 't_to_stop_s', 'margins_mm'):
            self.assertIn(k, out)
        self.assertIsNone(RB.stage2_stub_correct(None, None, 'W', 1.0, leg=2)['t_to_x0_s'])
        with self.assertRaises(RB.PathRefusal):
            RB.stage2_stub_correct(None, None, None, 1.0)

    def test_refused_is_terminal_and_keeps_the_first_reason(self):
        f = fresh(); f.rest(30.64, 91.0, dict(REC, t=95.0))
        first = f.reason
        self.assertFalse(f.takeover(31.0)); self.assertEqual(f.reason, first)

    def test_drift_rule_planted_cases(self):
        # part: raw distance - 3 >= 2.0 * t + 2.0; at t = 4.0 s the limit is 13.0 mm raw
        self.assertTrue(drift_ok(4.0, 13.0, 'part_y+')[0])
        self.assertTrue(drift_ok(4.0, 13.1, 'part_y-')[0])
        ok, why = drift_ok(4.0, 12.9, 'part_z-'); self.assertFalse(ok); self.assertIn('below', why)
        self.assertFalse(drift_ok(6.5, 17.9, 'part_y+')[0])     # 6.5 s stop: 18 mm raw needed
        self.assertTrue(drift_ok(6.5, 18.0, 'part_y+')[0])
        self.assertFalse(drift_ok(None, 20.0, 'part_y+')[0])     # time missing refuses for the part
        # hand: raw distance - 5 >= 2.0 mm, no creep term (the time is not used)
        self.assertTrue(drift_ok(None, 7.0, 'hand')[0])
        self.assertFalse(drift_ok(None, 6.9, 'hand')[0])
        self.assertTrue(drift_ok(100.0, 7.0, 'hand')[0])          # a long time does not change the hand rule
        # unknown key, missing or non-finite distance refuse
        self.assertFalse(drift_ok(4.0, 13.0, 'x+')[0])
        self.assertFalse(drift_ok(4.0, float('nan'), 'part_y+')[0])
        self.assertFalse(drift_ok(4.0, None, 'hand')[0])
        self.assertFalse(drift_ok(-1.0, 13.0, 'part_y+')[0])

    def test_numbers_of_the_drift_rule(self):
        """a, b and body motion each move the limit by their share; a and b do not touch the hand, the body motion does."""
        for a, b, body, need in ((2., 2., 0., 13.), (4., 2., 0., 15.), (2., 3.5, 0., 19.), (2., 2., 5.2, 18.2), (1., 1., 1., 9.)):
            self.assertTrue(drift_ok(4.0, need + 1e-6, 'part_z-', a, b, body)[0]); ok, why = drift_ok(4.0, need - 1e-6, 'part_z-', a, b, body); self.assertFalse(ok)
            self.assertIn('worst-case creep %.2f mm + %.1f mm error + %.2f mm body motion' % (4 * b, a, body), why)
            self.assertTrue(drift_ok(4.0, 7. + body + 1e-6, 'hand', a, b, body)[0]); ok, why = drift_ok(4.0, 7. + body - 1e-6, 'hand', a, b, body); self.assertFalse(ok); self.assertIn('+ %.2f mm body motion' % body, why)
        self.assertFalse(drift_ok(4.0, 50., 'part_z-', float('nan'))[0]); self.assertFalse(drift_ok(4.0, 50., 'hand', body=float('nan'))[0])

    def test_no_number_of_the_drift_rule_has_a_default(self):
        good = dict(a_mm=2.5, b_mm_s=3, body_mm=[[5.2, .1, 1.9], [1.0, .2, .9]], lag_mm=[.5, .1, .8]); self.assertEqual(RB.RunBFlow(planner_ok, corr_ok, drift=good).drift, dict(a_mm=2.5, b_mm_s=3.0, body_mm=((5.2, .1, 1.9), (1.0, .2, .9)), lag_mm=(.5, .1, .8)))
        for bad in (None, {}, 2.0, *({k: v for k, v in good.items() if k != x} for x in good), dict(good, more=1.), *(dict(good, body_mm=v) for v in (5.2, (5.2, 1.), ((1., 1., 1.),), ((1., 1., 1.), (1., 1.)), ((1., 1., 1.),) * 3)), *(dict(good, lag_mm=v) for v in (.5, (.5, .1), (.5,) * 4, None))):
            with self.assertRaisesRegex(ValueError, 'are needed, no default'): RB.RunBFlow(planner_ok, corr_ok, drift=bad)
        for k, x in (('a_mm', 10.1), ('b_mm_s', 10.1), ('body_mm', 20.1), ('lag_mm', 5.1)):
            for v in (0, 0.0, -1., float('nan'), float('inf'), x, 'x', None, True):
                for bad in ((dict(good, **{k: v}),) if k in ('a_mm', 'b_mm_s') else [dict(good, lag_mm=tuple(v if n == i else 1. for i in range(3))) for n in range(3)] if k == 'lag_mm' else (dict(good, body_mm=((v, 1., 1.), (1., 1., 1.))), dict(good, body_mm=((1., 1., 1.), (1., 1., v))))):
                    with self.assertRaisesRegex(ValueError, k + ' must be above 0 and at most'): RB.RunBFlow(planner_ok, corr_ok, drift=bad)

    def test_body_motion_per_leg_and_side(self):
        """Every margin 1 mm above its need without body motion: 1.5 mm on one side in one leg refuses exactly that leg by that side; the hand takes the largest side."""
        order = ('part_z-', 'part_y-', 'part_y+')             # shelf, divider, opposite wall, as in the setting
        def run(body, hand=20., longest=2.0, **margins):
            room = lambda *a, **k: dict(corr_ok(*a, **k), margins_mm=dict({x: 15.0 for x in order}, hand=hand, **margins), picture_max_s=longest if k.get('leg', 1) == 1 else None)
            f = Flow(planner_ok, room, drift=dict(TWO, body_mm=body)); f.base_shift = [0.0] * 6; f.takeover(30.64); to_stage1(f); f.image(32.0, 'W', SH)
            if not f.correct_now(32.0): return f, 1
            f.entry_done(33.5); f.set_stop_joints([0.0] * 8); f.image_stop(34.0, 'W', SH); return f, 'done' if f.correct_stop(34.0) else 2
        half = (.5, .5, .5); self.assertEqual(run((half, half))[1], 'done')
        for n, side in enumerate(order):
            much = tuple(1.5 if k == n else .5 for k in range(3))
            for body, leg in (((much, half), 1), ((half, much), 2)):
                f, end = run(body); self.assertEqual(end, leg, side); self.assertTrue(any('drift rule (leg %d): %s free distance' % (leg, side) in str(e) for e in f.log + [f.reason]), side)
                f, end = run(body, hand=8., **{side: 20.}); self.assertEqual(end, leg); self.assertTrue(any('drift rule (leg %d): hand free distance' % leg in str(e) for e in f.log + [f.reason]))
        # the longest wait at the stop is the one of the side with the least room, body motion of leg 1 taken off
        for body, margins, longest in ((half, {}, 1.75), ((.8, .1, .3), {}, 1.6), ((.8, .1, .3), {'part_z-': 16.}, 1.85), ((.8, .1, .3), {'part_y+': 14.5}, 1.85)):
            room = lambda *a, **k: dict(corr_ok(*a, **k), margins_mm=dict({x: 15.0 for x in order}, hand=20., **margins), picture_max_s=2.0)
            f = Flow(planner_ok, room, drift=dict(TWO, body_mm=(body, half))); f.base_shift = [0.0] * 6; f.takeover(30.64); to_stage1(f); f.image(32.0, 'W', SH); self.assertTrue(f.correct_now(32.0)); self.assertAlmostEqual(f.correct_result['picture_max_s'], longest, places=6)
        f, end = run((half, half), longest=.2); self.assertEqual(end, 1); self.assertIn('no time for the picture at the stop with the body motion (0.5, 0.5, 0.5) mm', f.reason)

    def test_lag_of_the_arm(self):
        """Subtracted by side like the body motion, in both legs, from the hand its largest value, and named in the refusal; it shortens the wait at the stop."""
        order = ('part_z-', 'part_y-', 'part_y+')
        def run(lag, hand=20., longest=2.0):
            room = lambda *a, **k: dict(corr_ok(*a, **k), margins_mm=dict({x: 15.0 for x in order}, hand=hand), picture_max_s=longest if k.get('leg', 1) == 1 else None)
            f = Flow(planner_ok, room, drift=dict(TWO, lag_mm=lag)); f.base_shift = [0.0] * 6; f.takeover(30.64); to_stage1(f); f.image(32.0, 'W', SH); return f, f.correct_now(32.0)
        f, ok = run((.5, .1, .8)); self.assertTrue(ok, f.reason); self.assertAlmostEqual(f.correct_result['picture_max_s'], 1.6, places=6)
        for n, side in enumerate(order):
            f, ok = run(tuple(1.5 if i == n else .1 for i in range(3))); self.assertFalse(ok); text = ' '.join(str(e) for e in f.log + [f.reason]); self.assertIn('drift rule (leg 1): %s free distance' % side, text); self.assertIn('+ 1.50 mm lag of the arm', text)
            f, ok = run(tuple(.9 if i == n else .1 for i in range(3)), hand=7.8); self.assertFalse(ok); self.assertIn('hand free distance', ' '.join(str(e) for e in f.log + [f.reason]))
        both = dict(TWO, body_mm=((.6, .1, .1), NO_BODY), lag_mm=(.6, .1, .1)); room = lambda *a, **k: dict(corr_ok(*a, **k), margins_mm=dict({x: 15.0 for x in order}, hand=20.), picture_max_s=2.0)
        f = Flow(planner_ok, room, drift=both); f.base_shift = [0.0] * 6; f.takeover(30.64); to_stage1(f); f.image(32.0, 'W', SH); self.assertFalse(f.correct_now(32.0))      # 0.6 + 0.6 mm of 1 mm: they add up

    def test_one_function_for_the_longest_wait(self):
        """The planner's value for its own distances; smaller ones take time only when the smallest side changes. A wait that would be negative never comes to an end 'is not a time': the drift rule refuses first."""
        old = {'part_z-': 20., 'part_y-': 22., 'part_y+': 25.}
        for new, want in (({'part_z-': 19.}, 1.5), ({'part_y-': 17.}, .5), ({'part_y+': 21.}, 2.), ({}, 2.), ({'part_z-': 12.}, -2.)): self.assertAlmostEqual(RB.wait_left(2., old, dict(old, **new), 2.), want, places=9)
        room = lambda *a, **k: dict(corr_ok(*a, **k), margins_mm=dict({x: 15.0 for x in old}, hand=20., **{'part_z-': 11.}), picture_max_s=2.)
        f = Flow(planner_ok, room, drift=TWO); f.base_shift = [0.0] * 6; f.takeover(30.64); to_stage1(f); f.image(32.0, 'W', SH); self.assertFalse(f.correct_now(32.0)); text = ' '.join(str(e) for e in f.log + [f.reason]); self.assertIn('drift rule (leg 1): part_z-', text); self.assertNotIn('is not a time', text)

    def test_correction_later_than_the_image_is_refused(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.1)); self.assertEqual(f.state, 'refused'); self.assertIn('after the image', f.reason)

    def test_retry_within_the_allowed_delay_is_charged(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            m = dict(corr_ok(paths, shift, W, t, leg)['margins_mm']); m['part_y+'] = m['part_y-'] = m['part_z-'] = 14.1
            return dict(corr_ok(paths, shift, W, t, leg), margins_mm=m)
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertTrue(f.correct_now(32.02))                    # 20 ticks after the image: allowed; 0.02 s charged (needs 14.04)
        def short(paths, shift, W, t, leg=1, q_now=None):
            m = dict(corr_ok(paths, shift, W, t, leg)['margins_mm']); m['part_y+'] = m['part_y-'] = m['part_z-'] = 14.02
            return dict(corr_ok(paths, shift, W, t, leg), margins_mm=m)
        h = to_stage1(fresh(corr=short)); h.image(32.0, 'W', SH)
        self.assertFalse(h.correct_now(32.02)); self.assertEqual(h.state, 'refused')   # 14.02 mm short of the charged 14.04 mm
    def test_stop_image_after_the_drift_budget_is_refused(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.correct_now(32.0); f.entry_done(33.0); f.set_stop_joints([0.0] * 8)
        self.assertFalse(f.image_stop(40.0, 'W2', SH)); self.assertIn('drift budget', f.reason)
    def test_stop_time_shorter_than_the_slot_refused(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            return dict(corr_ok(paths, shift, W, t, leg), t_to_stop_s=0.8, t_to_stop_end_s=3.3)
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.0)); self.assertIn('correction slot', f.reason)


    def test_end_of_stop_before_stop_plus_hold_refused(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            return dict(corr_ok(paths, shift, W, t, leg), t_to_stop_end_s=2.0)     # 2.0 < 1.5 + 2.5
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.0)); self.assertIn('before the stop', f.reason)

    def test_entry_done_before_the_slot_or_after_the_planner_stop_is_refused(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.correct_now(32.0)
        self.assertFalse(f.entry_done(32.5)); self.assertIn('correction slot', f.reason)
        g = to_stage1(fresh()); g.image(32.0, 'W', SH); g.correct_now(32.0)
        self.assertFalse(g.entry_done(40.0)); self.assertIn('planner stop time', g.reason)

    def test_base_shift_wrong_length_refused(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.base_shift = [0.0, 0.0]
        self.assertFalse(f.correct_now(32.0)); self.assertIn('six finite', f.reason)

    def test_result_without_path_is_refused(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            r = corr_ok(paths, shift, W, t, leg); r['path'] = None; return r
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.0)); self.assertIn('without a path', f.reason)

    def test_base_shift_missing_is_refused_by_name(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.base_shift = None
        self.assertFalse(f.correct_now(32.0)); self.assertIn('base shift missing', f.reason)

    def test_string_margin_is_refused_not_raised(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            m = dict(corr_ok(paths, shift, W, t, leg)['margins_mm']); m['hand'] = 'seven'
            return dict(corr_ok(paths, shift, W, t, leg), margins_mm=m)
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.0)); self.assertEqual(f.state, 'refused')

    def test_nan_ticks_refused(self):
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            return dict(corr_ok(paths, shift, W, t, leg), planning_ticks=float('nan'))
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH)
        self.assertFalse(f.correct_now(32.0)); self.assertEqual(f.state, 'refused')

    def test_leg2_gets_leg1_path_stop_image_and_leg_argument(self):
        seen = []
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            seen.append((paths, W, t, leg))
            return corr_ok(paths, shift, W, t, leg)
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', SH); f.correct_now(32.0); f.entry_done(33.0); f.set_stop_joints([0.0] * 8)
        f.image_stop(33.5, 'W2', SH); f.correct_stop(33.5)
        self.assertEqual(seen[1][0]['nominal'], 'N')            # the nominal dict, not the corrected leg 1
        self.assertEqual(seen[1][1:], ('W2', 33.5, 2))

    def test_stale_correction_is_cleared_at_the_image(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.correct_now(32.0)
        f.state = 'stage1'; f.image(33.0, 'W', SH)
        self.assertIsNone(f.correct_result)

    def test_stop_joints_before_the_entry_refused(self):
        f = to_stage1(fresh()); self.assertFalse(f.set_stop_joints([0.0] * 8)); self.assertEqual(f.state, 'refused')

    def test_stop_joints_from_an_abandoned_leg_are_cleared_by_the_next_image(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.correct_now(32.0); f.set_stop_joints([0.3] * 8)
        f.guard(33.0, True); f.arrived_waiting_point(33.4); f.image(33.5, 'W', SH)
        self.assertIsNone(f.q_stop)

    def test_feed_rest_waits_before_takeover_and_stops_after_the_record(self):
        class G:
            reason = 'accepted'
            n = 0
            def step(self, *a, **k):
                G.n += 1
                return dict(REC, t=31.0) if G.n >= 2 else None
        f = Flow(planner_ok, corr_ok); f.base_shift = [0.0] * 6
        self.assertIsNone(RB.feed_rest(f, G(), 30.0, None, None, None))      # before take-over: the gate steps, the flow does not
        f.takeover(30.64)
        self.assertTrue(RB.feed_rest(f, G(), 31.0, None, None, None)); self.assertEqual(f.state, 'plan')
        self.assertIsNone(RB.feed_rest(f, G(), 31.001, None, None, None))    # one tick later: no refusal

    def test_plan_without_pelvis_reference_refused_by_name(self):
        f = fresh(plan=lambda s, w: {'planning_ticks': 5, 'nominal': 'N'}); f.rest(30.64, 31.0, REC)
        self.assertFalse(f.plan(31.0, REC, None)); self.assertIn('pelvis_pos', f.reason)

    def test_plan_with_pelvis_reference_accepted(self):
        f = fresh(plan=lambda s, w: {'planning_ticks': 5, 'nominal': 'N', 'pelvis_pos': [0, 0, 0], 'pelvis_quat': [1, 0, 0, 0]})
        f.rest(30.64, 31.0, REC); self.assertTrue(f.plan(31.0, REC, None))

    def test_q_now_nine_values_from_v18_accepted_eight_from_v17(self):
        f = to_stage1(fresh()); f.image(32.0, 'W', SH); f.correct_now(32.0); f.entry_done(33.0)
        f.set_stop_joints([0.0] * 9); f.image_stop(33.5, 'W2', SH); self.assertTrue(f.correct_stop(33.5))
        g = to_stage1(fresh()); g.image(32.0, 'W', SH); g.correct_now(32.0); g.entry_done(33.0)
        g.set_stop_joints([0.0] * 10); g.image_stop(33.5, 'W2', SH); self.assertFalse(g.correct_stop(33.5)); self.assertIn('q_now', g.reason)

    def test_base_shift_units_pass_through_unchanged_planted_5mm_and_half_a_degree(self):
        import math
        seen = []
        def corr(paths, shift, W, t, leg=1, q_now=None, **kw):
            seen.append(list(shift)); return corr_ok(paths, shift, W, t, leg)
        shift = [0.005, 0.0, 0.0, 0.0, 0.0, math.radians(0.5)]    # metres (x, y, z), rotation vector rad (rx, ry, rz)
        f = to_stage1(fresh(corr=corr)); f.image(32.0, 'W', shift); f.correct_now(32.0)
        self.assertEqual(seen[0], shift)

    def test_constants_have_their_sources(self):
        self.assertEqual(RB.CORRECT_TICKS, 1000)
        self.assertEqual(RB.TABLE_FROM, 'nominal')
        self.assertEqual(RB.HAND_ERR_MM, 2.0)
        self.assertEqual(RB.W_ESTIMATE_TICKS, 500)


class Row0Cases(unittest.TestCase):
    def test_row0_is_image_plus_the_correction_slot(self):
        del CALLS_T_START[:]
        f = to_stage1(fresh())
        self.assertTrue(f.image(32.0, 'W', SH, t_picture=32.0 - RB.W_ESTIMATE_TICKS / 1000.0))
        self.assertTrue(f.correct_now(32.0))
        self.assertEqual(len(CALLS_T_START), 1)
        self.assertAlmostEqual(CALLS_T_START[0], 32.0 + RB.CORRECT_SLOT_TICKS / 1000.0, places=9)

    def test_picture_to_row0_is_wrist_plus_correction_slot(self):
        del CALLS_T_START[:]
        f = to_stage1(fresh())
        pic = 32.0 - RB.W_ESTIMATE_TICKS / 1000.0
        self.assertTrue(f.image(32.0, 'W', SH, t_picture=pic)); self.assertTrue(f.correct_now(32.0))
        self.assertAlmostEqual(CALLS_T_START[0] - pic, (RB.W_ESTIMATE_TICKS + RB.CORRECT_SLOT_TICKS) / 1000.0, places=9)

    def test_stop_correction_also_passes_row0_and_uses_the_nominal_path(self):
        del CALLS_T_START[:]
        f = to_stage1(fresh())
        self.assertTrue(f.image(32.0, 'W', SH)); self.assertTrue(f.correct_now(32.0))
        self.assertTrue(f.entry_done(33.0)); f.set_stop_joints([0.0] * 8)
        self.assertTrue(f.image_stop(33.5, 'W2', SH)); self.assertTrue(f.correct_stop(33.5))
        self.assertEqual(f.state, 'done'); self.assertEqual(len(CALLS_T_START), 2)
        self.assertAlmostEqual(CALLS_T_START[1], 33.5 + RB.CORRECT_SLOT_TICKS / 1000.0, places=9)


def wide(paths, shift, W, t, leg=1, q_now=None, t_start=None, **kw):
    # the same timing as corr_ok, with margins wide enough to pass the drift rule with a 50 ms delay charged
    r = corr_ok(paths, shift, W, t, leg, q_now, t_start)
    r['margins_mm'] = {k: 20.0 for k in r['margins_mm']}
    return r


class Row0WithDelayAndRealStub(unittest.TestCase):
    """The row-0 time is the correction call plus the slot (same value as ready_at), also with a late call, on both legs;
    and the real stub runs through the flow (it must accept t_start)."""
    def test_late_call_row0_equals_ready_at_on_leg1(self):
        del CALLS_T_START[:]
        f = to_stage1(fresh(corr=wide)); self.assertTrue(f.image(32.0, 'W', SH))
        self.assertTrue(f.correct_now(32.05))
        self.assertAlmostEqual(CALLS_T_START[0], 32.05 + RB.CORRECT_SLOT_TICKS / 1000.0, places=9)
        self.assertAlmostEqual(f.ready_at, CALLS_T_START[0], places=9)

    def test_late_call_row0_equals_ready_at_on_leg2(self):
        del CALLS_T_START[:]
        f = to_stage1(fresh(corr=wide)); self.assertTrue(f.image(32.0, 'W', SH)); self.assertTrue(f.correct_now(32.0))
        self.assertTrue(f.entry_done(33.0)); f.set_stop_joints([0.0] * 8)
        self.assertTrue(f.image_stop(33.5, 'W2', SH)); self.assertTrue(f.correct_stop(33.55))
        self.assertEqual(f.state, 'done')
        self.assertAlmostEqual(CALLS_T_START[1], 33.55 + RB.CORRECT_SLOT_TICKS / 1000.0, places=9)
        self.assertAlmostEqual(f.ready_at, CALLS_T_START[1], places=9)

    def test_real_stub_runs_through_the_flow(self):
        f = Flow(planner_ok, RB.stage2_stub_correct); f.base_shift = [0.0] * 6; f.takeover(30.64)
        to_stage1(f)
        self.assertTrue(f.image(32.0, 'W', SH))
        self.assertTrue(f.correct_now(32.0))
        self.assertEqual(f.state, 'entry')
        self.assertIsNone(getattr(f, 'reason', None))


class SlotSettingsCases(unittest.TestCase):
    def test_default_record_is_the_module_default(self):
        f = Flow(planner_ok, corr_ok)
        self.assertEqual(f.slots, {'W_ESTIMATE_TICKS': RB.W_ESTIMATE_TICKS, 'CORRECT_TICKS': RB.CORRECT_TICKS, 'CORRECT_LEG2_TICKS': RB.CORRECT_TICKS})
        self.assertEqual(f.log[0], ('slots', f.slots))

    def test_bad_slot_values_and_keys_are_refused_at_construction(self):
        for bad in ({'W_ESTIMATE_TICKS': 0}, {'CORRECT_TICKS': 1.5}, {'W_ESTIMATE_TICKS': True}, {'CORRECT_LEG2_TICKS': 0}, {'CORRECT_LEG2_TICKS': 1000.}, {'FOO': 500}):
            with self.assertRaises(ValueError):
                Flow(planner_ok, corr_ok, slots=bad)

    def test_a_one_second_estimate_slot_changes_the_picture_check(self):
        f = Flow(planner_ok, corr_ok, slots={'W_ESTIMATE_TICKS': 1000}); f.base_shift = [0.0] * 6; f.takeover(30.64)
        to_stage1(f)
        self.assertFalse(f.image(32.0, 'W', SH, t_picture=32.0 - 0.5))   # 0.5 s is not the 1.0 s slot
        self.assertIn('fixed slot is 1000 ticks', f.reason)
        g = Flow(planner_ok, corr_ok, slots={'W_ESTIMATE_TICKS': 1000}); g.base_shift = [0.0] * 6; g.takeover(30.64)
        to_stage1(g)
        self.assertTrue(g.image(32.0, 'W', SH, t_picture=31.0))

    def test_a_other_correction_slot_reaches_row_0(self):
        CALLS_T_START[:] = []
        f = Flow(planner_ok, corr_ok, slots={'CORRECT_TICKS': 1200}); f.base_shift = [0.0] * 6; f.takeover(30.64)
        to_stage1(f)
        self.assertTrue(f.image(32.0, 'W', SH)); self.assertTrue(f.correct_now(32.0))
        self.assertAlmostEqual(CALLS_T_START[0], 32.0 + 1.2, places=9)


class SlotOfEachLegCases(unittest.TestCase):
    def test_leg_2_keeps_its_own_correction_slot(self):
        """Row 0 comes 1.4 s after the estimate in leg 1 and 1.0 s after it in leg 2; the computing time is held against the slot of its leg."""
        CALLS_T_START[:] = []
        f = Flow(planner_ok, corr_ok, slots={'CORRECT_TICKS': 1400, 'CORRECT_LEG2_TICKS': 1000}); f.base_shift = [0.0] * 6; f.takeover(30.64)
        to_stage1(f)
        self.assertTrue(f.image(32.0, 'W', SH)); self.assertTrue(f.correct_now(32.0)); self.assertAlmostEqual(f.ready_at, 33.4, places=9)
        self.assertTrue(f.entry_done(33.5)); f.set_stop_joints([0.0] * 9)
        self.assertTrue(f.image_stop(34.0, 'W', SH)); self.assertTrue(f.correct_stop(34.0)); self.assertAlmostEqual(f.ready_at, 35.0, places=9)
        self.assertTrue(all(abs(a - b) < 1e-9 for a, b in zip(CALLS_T_START, (33.4, 35.0)))); self.assertEqual(len(CALLS_T_START), 2)


class PictureSlotCases(unittest.TestCase):
    """The drift is charged from the picture time; the picture-to-estimate time must be the fixed slot."""
    def test_picture_slot_correct_is_identical_to_the_old_call(self):
        a = to_stage1(fresh()); b = to_stage1(fresh())
        slot = RB.W_ESTIMATE_TICKS / 1000.0
        self.assertTrue(a.image(32.0, 'W', SH))
        self.assertTrue(b.image(32.0, 'W', SH, t_picture=32.0 - slot))
        self.assertEqual(a.t_image, b.t_image)
        self.assertAlmostEqual(b.t_picture, 32.0 - slot, places=9)
        self.assertTrue(a.correct_now(32.0)); self.assertTrue(b.correct_now(32.0))
        self.assertEqual(a.state, b.state); self.assertEqual(a.reason if a.state == 'refused' else '', b.reason if b.state == 'refused' else '')

    def test_slot_one_tick_longer_is_refused(self):
        f = to_stage1(fresh())
        slot = RB.W_ESTIMATE_TICKS / 1000.0
        self.assertFalse(f.image(32.0, 'W', SH, t_picture=32.0 - slot - 0.001))
        self.assertEqual(f.state, 'refused'); self.assertIn('picture to estimate', f.reason)

    def test_slot_one_tick_shorter_is_refused(self):
        f = to_stage1(fresh())
        slot = RB.W_ESTIMATE_TICKS / 1000.0
        self.assertFalse(f.image(32.0, 'W', SH, t_picture=32.0 - slot + 0.001))
        self.assertEqual(f.state, 'refused'); self.assertIn('picture to estimate', f.reason)

    def test_malformed_picture_time_is_refused_by_name_on_both_legs(self):
        for bad in (float('nan'), float('inf'), float('-inf'), 'x', [1.0]):
            f = to_stage1(fresh())
            self.assertFalse(f.image(32.0, 'W', SH, t_picture=bad))
            self.assertEqual(f.state, 'refused'); self.assertIn('picture time', f.reason)
            g = to_stage1(fresh()); self.assertTrue(g.image(32.0, 'W', SH)); self.assertTrue(g.correct_now(32.0))
            self.assertTrue(g.entry_done(33.0)); g.set_stop_joints([0.0] * 8)
            self.assertFalse(g.image_stop(33.5, 'W2', SH, t_picture=bad))
            self.assertEqual(g.state, 'refused'); self.assertIn('picture time', g.reason)

    def test_stop_picture_slot_is_checked_too(self):
        f = to_stage1(fresh())
        self.assertTrue(f.image(32.0, 'W', SH))
        self.assertTrue(f.correct_now(32.0))
        self.assertTrue(f.entry_done(33.0)); f.set_stop_joints([0.0] * 8)
        slot = RB.W_ESTIMATE_TICKS / 1000.0
        self.assertTrue(f.image_stop(33.5, 'W2', SH, t_picture=33.5 - slot))
        self.assertTrue(f.correct_stop(33.5)); self.assertEqual(f.state, 'done')
        g = to_stage1(fresh()); self.assertTrue(g.image(32.0, 'W', SH)); self.assertTrue(g.correct_now(32.0))
        self.assertTrue(g.entry_done(33.0)); g.set_stop_joints([0.0] * 8)
        self.assertFalse(g.image_stop(33.5, 'W2', SH, t_picture=33.5 - slot - 0.001))
        self.assertEqual(g.state, 'refused'); self.assertIn('image_stop', g.reason)


class NominalPathForBothLegs(unittest.TestCase):
    """The stop correction is made from the nominal path, with the base shift applied once (not from the corrected leg 1)."""

    def test_stop_correction_gets_the_nominal_dict_and_the_shift_once(self):
        import numpy as np
        calls = []

        def rec(paths, shift, W, t, leg=1, q_now=None, **kw):
            calls.append((paths, list(shift), leg))
            return corr_ok(paths, shift, W, t, leg, q_now)
        f = fresh(corr=rec)
        nom = {'planning_ticks': 5000, 'nominal': 'N', 'pelvis_pos': [0.0, 0.0, 0.0], 'pelvis_quat': [1.0, 0.0, 0.0, 0.0]}
        f.paths = nom
        f.corrected = {'path': 'corrected-leg-1'}
        f.state = 'correct_stop'; f.q_stop = [0.0] * 8; f.W_stop = np.eye(4); f.t_stop_image = 31.0
        f.base_shift = [0.003, 0.0, 0.0, 0.0, 0.0, 0.0]
        f.correct_stop(31.0)
        self.assertEqual(len(calls), 1)
        self.assertIs(calls[0][0], nom)                    # the nominal dict, never the corrected leg 1
        self.assertEqual(calls[0][1][0], 0.003)            # the shift as given, once
        self.assertEqual(calls[0][2], 2)


if __name__ == '__main__':
    unittest.main()
