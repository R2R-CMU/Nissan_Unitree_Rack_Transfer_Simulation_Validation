"""TRIM_ONE_CLOSEOUT range close-out: aim and trigger, window, step-in budget, no brake at standstill, run-out
learning, wrong edge, no fit, NaN, repeated frames, at-rest flicker, brake timeout, consistency gate, interface, flag."""
import math
import os
import unittest
from unittest import mock

from trimstack import closeout as C


def decide_seq(st, seq, t0=0.0, dt=0.1):
    out, t = [], t0
    for rng, lat, yaw, speed, at_rest, fit_ok, fid in seq:
        out.append(C.decide(st, t, rng, lat, yaw, speed, at_rest, fit_ok, frame_id=fid))
        t += dt
    return out


def stop_at(st, rest_range, lat=0.02, yaw=0.0, n=6, t0=0.0):
    """Brake from the trigger, then a stop at rest_range, n fit frames. Returns the actions."""
    acts = [C.decide(st, t0, C.brake_trigger_range(aim=st.aim, runout=st.runout_first), lat, yaw, 0.28, False, True, frame_id=-1)]
    t = t0 + 1.0
    for i in range(n):
        acts.append(C.decide(st, t, rest_range, lat, yaw, 0.0, True, True, frame_id=i))
        t += 0.3
    return acts


class Flag(unittest.TestCase):
    def test_default_off(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop(C.ENV, None)
            self.assertFalse(C.enabled())

    def test_on_with_one(self):
        with mock.patch.dict(os.environ, {C.ENV: '1'}):
            self.assertTrue(C.enabled())


class Parameters(unittest.TestCase):
    def test_new_window_defaults(self):
        st = C.CloseoutState()
        self.assertAlmostEqual(st.goal_range, 0.38)
        self.assertAlmostEqual(C.AIM_FIRST_M, 0.42)
        self.assertAlmostEqual(st.range_lo, 0.38)
        self.assertAlmostEqual(st.range_hi, 0.44)
        self.assertAlmostEqual(st.goal_lat, 0.02)
        self.assertAlmostEqual(st.lat_tol, 0.04)
        self.assertAlmostEqual(st.yaw_tol, math.radians(5.0))
        self.assertEqual(C.MAX_STEP_INS, 2)

    def test_first_trigger_centres_direct_stop_on_aim(self):
        trig = C.brake_trigger_range(aim=C.AIM_FIRST_M, runout=C.RUNOUT_MEAN_M)
        self.assertAlmostEqual(trig - C.RUNOUT_MEAN_M, 0.42)

    def test_worst_runout_still_ends_at_030(self):
        trig = C.brake_trigger_range(aim=C.AIM_FIRST_M, runout=C.RUNOUT_MEAN_M)
        self.assertGreaterEqual(trig - C.RUNOUT_WORST_M, 0.30)

    def test_navigation_lead_matches_closeout_trigger(self):
        self.assertAlmostEqual(C.brake_trigger_range(aim=C.AIM_FIRST_M, runout=C.RUNOUT_LOGGED_COMP_M) - 0.38, 0.131, places=6)

    def test_window_is_parameter(self):
        st = C.CloseoutState(range_lo=0.30, range_hi=0.46, lat_tol=0.08)
        acts = stop_at(st, 0.45, lat=0.02)
        self.assertEqual(acts[-1], ('done', None))


class Window(unittest.TestCase):
    def test_done_inside_window(self):
        st = C.CloseoutState()
        self.assertEqual(stop_at(st, 0.38)[-1], ('done', None))

    def test_done_at_band_edges(self):
        for r in (0.38, 0.44):
            st = C.CloseoutState()
            self.assertEqual(stop_at(st, r)[-1], ('done', None), r)

    def test_lateral_outside_holds_immediately(self):
        st = C.CloseoutState()
        self.assertEqual(stop_at(st, 0.38, lat=0.08)[-1], ('hold', 'lateral_outside'))

    def test_yaw_outside_holds_immediately(self):
        st = C.CloseoutState()
        self.assertEqual(stop_at(st, 0.38, yaw=math.radians(6))[-1], ('hold', 'yaw_outside'))

    def test_overshoot_below_band_holds_never_backwards(self):
        st = C.CloseoutState()
        acts = stop_at(st, 0.30)
        self.assertEqual(acts[-1], ('hold', 'overshoot'))
        self.assertFalse(any(a[0] == 'step' and a[1] < 0 for a in acts))


class Steps(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(C, 'PULSE_TABLE', [(0.28, 1.0, 0.30, 0.03)])     # a measured row (test only)
        p.start()
        self.addCleanup(p.stop)

    def test_step_is_remaining_minus_runout_and_aims_at_goal(self):
        st = C.CloseoutState()
        acts = stop_at(st, 0.50)
        steps = [a for a in acts if a[0] == 'step']
        self.assertTrue(steps)
        self.assertAlmostEqual(steps[0][1], min(0.50 - 0.38 - st.runout_est, C.STEP_MAX_M), places=3)
        self.assertEqual(st.aim, st.goal_range)

    def test_just_above_window_steps_not_holds(self):
        st = C.CloseoutState()
        acts = stop_at(st, 0.49)                    # above the 0.48 m band edge at lateral 0.02, remaining below the run-out
        steps = [a for a in acts if a[0] == 'step']
        self.assertAlmostEqual(steps[0][1], 0.49 - 0.38 - st.runout_est, places=3)
        self.assertEqual(st.step_ins, 1)

    def test_step_budget_then_hold(self):
        st = C.CloseoutState()
        st.step_ins = C.MAX_STEP_INS
        self.assertEqual(stop_at(st, 0.50)[-1], ('hold', 'step_budget'))

    def test_step_in_does_not_brake_at_standstill(self):
        st = C.CloseoutState()
        st.stage = 'stepwalk'
        st.step_ins = 1
        st.first_done = True
        st.aim = 0.38
        st.step_speed = 0.28
        act = C.decide(st, 1.0, 0.40, 0.04, 0.0, 0.0, True, True)
        self.assertEqual(act, ('walk', 0.28))


class RunoutLearning(unittest.TestCase):
    def test_runout_never_below_recorded_mean(self):
        st = C.CloseoutState()
        st.brake_range, st.brake_t, st.brake_speed = 0.50, 0.0, 0.28
        st.stage = 'braking'
        for i in range(6):
            C.decide(st, 1.0 + 0.1 * i, 0.4849, 0.02, 0.0, 0.0, True, True, frame_id=i)
        self.assertGreaterEqual(st.runout_est, C.RUNOUT_MEAN_M)

    def test_runout_not_learned_from_slow_brake(self):
        st = C.CloseoutState()
        st.brake_range, st.brake_t, st.brake_speed = 0.50, 0.0, 0.05
        st.stage = 'braking'
        est0 = st.runout_est
        for i in range(6):
            C.decide(st, 1.0 + 0.1 * i, 0.30, 0.02, 0.0, 0.0, True, True, frame_id=i)
        self.assertEqual(st.runout_est, est0)


class ReviewFindings(unittest.TestCase):
    def test_lateral_jump_at_rest_is_not_believed(self):
        st = C.CloseoutState()
        st.stage = 'rest'
        st.last_lat = 0.02
        st.rest_t0 = 0.0
        act = C.decide(st, 5.0, 0.38, 0.02 + 0.10, 0.0, 0.0, True, True)
        self.assertEqual(act, ('stand', None))

    def test_no_brake_without_fit(self):
        st = C.CloseoutState()
        act = C.decide(st, 0.0, float('nan'), 0.02, 0.0, 0.28, False, True)
        self.assertEqual(act[0], 'stand')          # no accepted fit yet: no walk (review 2026-12-23), and no brake
        self.assertIsNone(st.brake_t)

    def test_no_fit_near_trigger_holds_after_long_gap(self):
        st = C.CloseoutState()
        st.last_valid_range = 0.45
        st.last_fit_t = -2.5                       # 2.5 s since the last fit: beyond the dead-reckoning window
        self.assertEqual(C.decide(st, 0.0, None, None, None, 0.28, False, False), ('hold', 'no_fit_near'))

    def test_short_gap_near_trigger_dead_reckons_to_brake(self):
        st = C.CloseoutState()
        st.last_valid_range = 0.48
        st.last_fit_t = 0.0
        # 0.3 s after the last fit at 0.48 m, walking 0.28 m/s: estimate 0.396, trigger 0.464 -> brake
        act = C.decide(st, 0.3, None, None, None, 0.28, False, False)
        self.assertEqual(act, ('brake', None))
        self.assertTrue(any(r['kind'] == 'brake_dead_reckoned' for r in st.log))

    def test_one_missing_frame_does_not_hold(self):
        st = C.CloseoutState()
        seq = [(0.80, 0.02, 0.0, 0.28, False, True, 0), (None, None, None, 0.28, False, False, 1),
               (0.70, 0.02, 0.0, 0.28, False, True, 2)]
        acts = decide_seq(st, seq)
        self.assertEqual(acts[1][0], 'walk')
        self.assertNotEqual(acts[-1][0], 'hold')

    def test_no_fit_far_walks_then_holds(self):
        st = C.CloseoutState()
        st.last_valid_range = 1.2
        acts = [C.decide(st, 0.1 * i, None, None, None, 0.28, False, False) for i in range(25)]
        self.assertEqual(acts[0][0], 'walk')
        self.assertEqual(acts[-1], ('hold', 'no_fit'))

    def test_repeated_frame_counts_once(self):
        st = C.CloseoutState()
        st.stage = 'rest'
        st.rest_t0 = 0.0
        for i in range(10):
            C.decide(st, 0.1 * i, 0.38, 0.02, 0.0, 0.0, True, True, frame_id='same')
        self.assertLessEqual(len(st.rest_frames), 1)

    def test_at_rest_flicker_restarts_average(self):
        st = C.CloseoutState()
        st.stage = 'rest'
        st.rest_t0 = 0.0
        for i in range(4):
            C.decide(st, 1.0 + i, 0.38, 0.02, 0.0, 0.0, True, True, frame_id=i)
        self.assertEqual(C.decide(st, 5.0, 0.38, 0.02, 0.0, 0.2, False, True, frame_id=5), ('stand', None))
        self.assertEqual(st.rest_frames, [])

    def test_brake_timeout_holds(self):
        st = C.CloseoutState()
        st.stage = 'braking'
        st.brake_t = 0.0
        self.assertEqual(C.decide(st, C.BRAKE_TIMEOUT_S + 0.5, 0.5, 0.02, 0.0, 0.1, False, True),
                         ('hold', 'brake_timeout'))

    def test_done_and_hold_are_sticky(self):
        st = C.CloseoutState()
        stop_at(st, 0.38)
        self.assertEqual(C.decide(st, 99.0, 0.9, 0.5, 0.5, 0.0, True, True), ('done', None))
        st2 = C.CloseoutState()
        stop_at(st2, 0.30)
        self.assertEqual(C.decide(st2, 99.0, 0.38, 0.02, 0.0, 0.0, True, True), ('hold', 'overshoot'))


class Gate(unittest.TestCase):
    def test_five_consistent_fits_accepted(self):
        g = C.ConsistencyGate()
        acc = [g.push(0.50, -0.150, 0.0)[0] for _ in range(5)]
        self.assertFalse(any(acc[:4]))
        self.assertTrue(acc[4])

    def test_wrong_edge_rejected(self):
        g = C.ConsistencyGate()
        self.assertFalse(any(g.push(0.50, -0.42, 0.0)[0] for _ in range(6)))

    def test_jump_resets_run(self):
        g = C.ConsistencyGate()
        for _ in range(4):
            g.push(0.50, -0.150, 0.0)
        self.assertFalse(g.push(0.50, -0.100, 0.0)[0])

    def test_no_fit_clears(self):
        g = C.ConsistencyGate()
        for _ in range(4):
            g.push(0.50, -0.150, 0.0)
        self.assertEqual(g.push(None, None, 0.0), (False, None))
        self.assertEqual(g.buf, [])

    def test_range_spread_rejected(self):
        g = C.ConsistencyGate()
        res = [g.push(r, -0.150, 0.0)[0] for r in (0.50, 0.50, 0.50, 0.50, 0.60)]
        self.assertFalse(res[-1])

    def test_nan_clears(self):
        g = C.ConsistencyGate()
        for _ in range(4):
            g.push(0.50, -0.150, 0.0)
        self.assertEqual(g.push(float('nan'), -0.150, 0.0), (False, None))


class Interface(unittest.TestCase):
    def test_none_until_gate_accepts(self):
        g = C.ConsistencyGate()
        self.assertTrue(all(C.fit_measurement(0.0, 0.50, -0.150, 0.0, 0.0, g) is None for _ in range(4)))

    def test_fields_after_gate(self):
        g = C.ConsistencyGate()
        m = None
        for _ in range(5):
            m = C.fit_measurement(0.0, 0.50, -0.150, 0.0, 0.01, g)
        self.assertIsInstance(m, C.Measurement)
        self.assertAlmostEqual(m.range_m, 0.50)
        self.assertAlmostEqual(m.lat_m, -0.150)
        self.assertEqual(m.source, 'fit')

    def test_nan_range_gives_none(self):
        g = C.ConsistencyGate()
        self.assertIsNone(C.fit_measurement(0.0, float('nan'), -0.150, 0.0, 0.0, g))


class Replay(unittest.TestCase):
    def test_same_inputs_same_log(self):
        seq = [(0.50, 0.02, 0.0, 0.28, False, True, None)] * 2 + [(0.38, 0.02, 0.0, 0.0, True, True, k) for k in range(8)]
        a, b = C.CloseoutState(), C.CloseoutState()
        self.assertEqual(decide_seq(a, seq), decide_seq(b, seq))
        self.assertEqual(a.log, b.log)


class StepInPath(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(C, 'PULSE_TABLE', [(0.28, 1.0, 0.30, 0.03)])     # a measured row (test only)
        p.start()
        self.addCleanup(p.stop)

    """Coordinator item 4 (policy level): short stop -> one step-in -> window; second short stop -> second step-in
    -> hold; no measurement -> hold. A short stop is a rest ABOVE the window (range too large)."""

    def _brake_then_rest(self, st, rest, t):
        """Moving frame at the trigger (brake), then rest frames at 'rest'. Returns (actions, t_end)."""
        acts = [C.decide(st, t, C.brake_trigger_range(aim=st.aim, runout=st.runout_est if st.first_done else st.runout_first),
                         0.02, 0.0, 0.28, False, True, frame_id=('m', t))]
        t += 1.0
        for i in range(8):
            acts.append(C.decide(st, t, rest, 0.02, 0.0, 0.0, True, True, frame_id=('r', t)))
            t += 0.3
        return acts, t

    def _walk_brake_rest(self, st, rest, t):
        """After a step: walk until the trigger (moving), then rest at 'rest'."""
        acts = []
        for k in range(20):
            rng = max(0.49 - 0.02 * k, 0.40)           # the base really travels: the walk brakes after 0.02 m
            act = C.decide(st, t, rng, 0.02, 0.0, 0.28, False, True, frame_id=('w', t))
            acts.append(act)
            t += 0.1
            if act[0] == 'brake':
                break
        more, t = self._brake_then_rest(st, rest, t)
        return acts + more, t

    def test_short_stop_one_step_in_then_window(self):
        st = C.CloseoutState(aim=0.40)                       # the policy's default aim is 0.38 (AIM_FIRST_M): use the 0.40 case
        acts, t = self._brake_then_rest(st, 0.50, 0.0)       # rest 0.47 m: above the 0.44 m window
        self.assertEqual(st.step_ins, 1)
        acts2, t = self._walk_brake_rest(st, 0.39, t + 0.5)  # step-in stops at the goal and lands in the window
        self.assertEqual(acts2[-1], ('done', None))

    def test_second_short_stop_second_step_in_then_hold(self):
        st = C.CloseoutState(aim=0.40)
        _, t = self._brake_then_rest(st, 0.50, 0.0)
        self.assertEqual(st.step_ins, 1)
        _, t = self._walk_brake_rest(st, 0.50, t + 0.5)      # second short stop -> step 2
        self.assertEqual(st.step_ins, 2)
        acts, t = self._walk_brake_rest(st, 0.50, t + 0.5)   # third short stop: budget spent -> hold
        self.assertEqual(acts[-1], ('hold', 'step_budget'))

    def test_no_measurement_holds(self):
        st = C.CloseoutState()
        st.last_valid_range = 0.48
        st.last_fit_t = -2.5                                  # no measurement for 2.5 s near the trigger
        self.assertEqual(C.decide(st, 0.0, None, None, None, 0.0, True, False), ('hold', 'no_fit_near'))




class AgeCompensation(unittest.TestCase):
    """Item 1: range and lateral brought to the current time from the command history (known pose)."""

    def test_forward_walk_shrinks_range_by_speed_times_age(self):
        hist = [(0.1 * k, 0.1, 0.28, 0.0, 0.0) for k in range(1, 11)]      # 1 s at 0.28 m/s, straight
        r, y = C.compensate(hist, t_frame=0.0, t_now=1.0, rng=0.90, y=0.02)
        self.assertAlmostEqual(r, 0.90 - 0.28, places=6)
        self.assertAlmostEqual(y, 0.02, places=9)

    def test_age_100_ms_at_028_is_28_mm(self):
        hist = [(0.1, 0.1, 0.28, 0.0, 0.0)]
        r, _ = C.compensate(hist, t_frame=0.0, t_now=0.1, rng=0.50, y=0.0)
        self.assertAlmostEqual(r, 0.50 - 0.028, places=6)

    def test_lateral_speed_moves_y(self):
        hist = [(0.1 * k, 0.1, 0.0, 0.05, 0.0) for k in range(1, 6)]     # 0.05 m/s sideways for 0.5 s
        r, y = C.compensate(hist, t_frame=0.0, t_now=0.5, rng=0.40, y=-0.15)
        self.assertAlmostEqual(y, -0.15 + 0.025, places=6)
        self.assertAlmostEqual(r, 0.40, places=9)

    def test_yaw_projects_forward_speed_onto_lateral(self):
        psi = math.radians(30)
        hist = [(0.1, 0.1, 0.28, 0.0, psi)]
        r, y = C.compensate(hist, t_frame=0.0, t_now=0.1, rng=0.50, y=0.0)
        self.assertAlmostEqual(r, 0.50 - 0.028 * math.cos(psi), places=6)
        self.assertAlmostEqual(y, 0.028 * math.sin(psi), places=6)

    def test_samples_before_the_frame_are_not_counted(self):
        hist = [(0.05, 0.05, 0.28, 0.0, 0.0), (0.2, 0.15, 0.28, 0.0, 0.0)]
        r, _ = C.compensate(hist, t_frame=0.1, t_now=0.2, rng=0.50, y=0.0)
        self.assertAlmostEqual(r, 0.50 - 0.28 * 0.10, places=6)     # only the part of the 0.15 s entry after the frame

    def test_prune_keeps_only_recent(self):
        hist = [(0.1 * k, 0.1, 0.0, 0.0, 0.0) for k in range(1, 30)]
        self.assertTrue(all(h[0] >= 2.9 - 1.0 for h in C.prune(hist, 2.9)))


class ResidualGateTests(unittest.TestCase):
    def _walk_hist(self, t_end, v=0.28):
        return [(0.1 * k, 0.1, v, 0.0, 0.0) for k in range(1, int(round(t_end / 0.1)) + 1)]

    def test_walking_track_accepted_and_wrong_edge_rejected(self):
        g = C.ResidualGate()
        acc = []
        for k in range(1, 30):
            t = 0.1 * k
            r = 0.80 - 0.028 * k               # true range, walking 0.28 m/s
            wrong = k in (12,)
            lat = -0.42 if wrong else 0.02                  # navigation lateral near the goal; the wrong edge sits far away
            acc.append(g.push(t, r, lat, True, self._walk_hist(t)))
        self.assertFalse(any(acc[11:12]))                    # the wrong edge is rejected
        self.assertTrue(all(acc[6:11]))                      # good frames accepted after the lock
        self.assertTrue(all(acc[12:]))

    def test_wrong_edge_at_start_does_not_lock(self):
        g = C.ResidualGate()
        res = [g.push(0.1 * k, 0.50, -0.35, False, []) for k in range(1, 6)]     # consistent but 0.37 m from the goal
        self.assertFalse(any(res))

    def test_lock_needs_three_consistent_fits(self):
        g = C.ResidualGate()
        res = [g.push(0.1 * k, 0.50, 0.02, False, []) for k in range(1, 4)]
        self.assertEqual(res, [False, False, True])

    def test_residual_limit_tighter_standing(self):
        for dy, expect in ((0.004, True), (0.008, False)):
            g = C.ResidualGate()
            for k in range(1, 4):
                g.push(0.1 * k, 0.50, 0.02, False, [])
            self.assertEqual(g.push(0.4, 0.50, 0.02 + dy, False, []), expect, dy)   # 5 mm limit while standing

    def test_long_gap_drops_the_lock(self):
        g = C.ResidualGate()
        for k in range(1, 4):
            g.push(0.1 * k, 0.50, 0.02, False, [])
        self.assertFalse(g.push(2.0, 0.50, 0.02, False, []))     # 1.9 s gap: lock dropped, buffer restarts
        self.assertIsNone(g.lock)


class StaleMeasurement(unittest.TestCase):
    def test_gap_over_06_s_near_the_rack_holds_not_walks(self):
        st = C.CloseoutState()
        st.last_valid_range = 0.55                     # near the rack (<= 0.60 m), well outside the trigger
        st.last_fit_t = -2.5                           # gap 2.5 s: beyond the dead-reckoning window
        self.assertEqual(C.decide(st, 0.0, None, None, None, 0.28, False, False), ('hold', 'no_fit_near'))

    def test_gap_over_06_s_far_from_the_rack_keeps_walking_then_holds_on_no_fit(self):
        st = C.CloseoutState()
        st.last_valid_range = 1.2
        st.last_fit_t = -1.0
        self.assertEqual(C.decide(st, 0.0, None, None, None, 0.28, False, False)[0], 'walk')


class WaistGuard(unittest.TestCase):
    """Waist guard: a valid fit taken with the waist off the nominal carry posture holds (waist_not_nominal)."""

    def test_nominal_waist_passes(self):
        self.assertTrue(C.waist_nominal((0.002, -0.005, 0.011)))

    def test_axis_beyond_tolerance_fails(self):
        self.assertFalse(C.waist_nominal((0.0, 0.08, 0.0)))
        self.assertFalse(C.waist_nominal((-0.06, 0.0, 0.0)))

    def test_missing_or_nonfinite_waist_is_not_nominal(self):
        self.assertFalse(C.waist_nominal(None))
        self.assertFalse(C.waist_nominal((0.0, float('nan'), 0.0)))

    def test_off_nominal_fit_holds_with_reason(self):
        st = C.CloseoutState()
        act = C.decide(st, 1.0, 0.55, 0.02, 0.0, 0.0, True, True, waist=(0.0, 0.2, 0.0))
        self.assertEqual(act, ('hold', 'waist_not_nominal'))
        self.assertEqual(st.stage, 'hold')
        self.assertEqual(C.decide(st, 1.1, 0.55, 0.02, 0.0, 0.0, True, True, waist=(0.0, 0.0, 0.0)),
                         ('hold', 'waist_not_nominal'))

    def test_nominal_waist_does_not_change_decision(self):
        a, b = C.CloseoutState(), C.CloseoutState()
        ra = C.decide(a, 1.0, 0.55, 0.02, 0.0, 0.0, True, True)
        rb = C.decide(b, 1.0, 0.55, 0.02, 0.0, 0.0, True, True, waist=(0.0, 0.0, 0.0))
        self.assertEqual(ra, rb)
        self.assertEqual(a.stage, b.stage)

    def test_no_fit_with_bad_waist_does_not_hold_by_waist(self):
        st = C.CloseoutState()
        act = C.decide(st, 1.0, None, None, None, 0.0, True, False, waist=(0.0, 0.3, 0.0))
        self.assertNotEqual(act, ('hold', 'waist_not_nominal'))


class PulseAndBand(unittest.TestCase):
    def test_table_starts_empty_and_short_stop_holds(self):
        self.assertEqual(C.PULSE_TABLE, [])
        st = C.CloseoutState(aim=0.40)
        self.assertEqual(stop_at(st, 0.50)[-1], ('hold', 'step_too_small'))

    def test_pulse_row_covers_distance_with_spread(self):
        rows = [(0.28, 1.0, 0.30, 0.03), (0.40, 0.5, 0.12, 0.02)]
        self.assertEqual(C.pulse_row(0.09, rows), rows[1])
        self.assertEqual(C.pulse_row(0.15, rows), rows[0])
        self.assertIsNone(C.pulse_row(0.30, rows))            # 0.30 + spread 0.03 is not covered by 0.30

    def test_band_points(self):
        self.assertEqual(C.window_band(0.02), (0.38, 0.48))
        self.assertEqual(C.window_band(-0.03), (0.46, 0.50))
        self.assertEqual(C.window_band(0.07), (0.38, 0.42))
        lo, hi = C.window_band(-0.10)
        self.assertEqual((lo, hi), (0.46, 0.50))              # clamped outside the measured lateral range

    def test_unslanted_window_uses_fields(self):
        st = C.CloseoutState(range_lo=0.30, range_hi=0.46, lat_tol=0.08, slanted=False)
        self.assertEqual(stop_at(st, 0.45, lat=0.02)[-1], ('done', None))


if __name__ == '__main__':
    unittest.main()
