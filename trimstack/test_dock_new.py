"""TRIM_ONE_NEW pure helpers (development, default off): creep speed, walk clock, lateral dead band, spec schema,
yaw steps, fresh-fit gate, hold judge. No simulation. Behaviour of the walk itself is NOT covered here."""
import json
import math
import os
import tempfile
import unittest

import numpy as np

from trimstack import navigation as nav
from trimstack import place_base_gate as pg


class CreepAndClock(unittest.TestCase):
    def test_creep_speed_above_threshold(self):
        self.assertAlmostEqual(nav.one_creep_vx(True), 0.28)
        self.assertIsNone(nav.one_creep_vx(False))
        self.assertGreaterEqual(nav.ONE_CREEP_VX, 0.20)

    def test_walk_limit_scales_with_distance(self):
        self.assertAlmostEqual(nav.one_walk_limit(1.0, 0.0), 1.0 + nav.ONE_WALK_PAD_S)
        self.assertAlmostEqual(nav.one_walk_limit(1.0, 0.30), 1.0 + nav.ONE_WALK_PAD_S + 2.0)
        self.assertAlmostEqual(nav.one_walk_limit(1.0, -0.05), 1.0 + nav.ONE_WALK_PAD_S)

    def test_floor_at_old_clock_is_in_the_walk_not_the_helper(self):
        # the walk uses max(5.6, one_walk_limit(...)); the helper alone gives 4.7 s for the fold-on start (ex 0.2565)
        self.assertLess(nav.one_walk_limit(0.0, 0.2565), 5.6)


class LateralDeadBand(unittest.TestCase):
    def test_sub_threshold_lateral_is_zero(self):
        for v in (0.02, 0.08, 0.135, -0.14, -0.2):
            self.assertEqual(nav.one_lat_cmd(v), 0.0)

    def test_threshold_lateral_is_kept(self):
        self.assertAlmostEqual(nav.one_lat_cmd(0.25), 0.25)
        self.assertAlmostEqual(nav.one_lat_cmd(-0.30), -0.30)


class SpecSchema(unittest.TestCase):
    def _load_text(self, text):
        with tempfile.TemporaryDirectory(prefix='spec-') as d:
            p = os.path.join(d, 'spec.json')
            with open(p, 'w') as f:
                f.write(text)
            return nav.read_one_spec(p)

    def _dump(self, obj):
        return json.dumps(obj)

    def test_defaults_match_carry_constants(self):
        from trimstack import carry
        s = self._load_text(self._dump(dict(nav.ONE_SPEC_DEFAULT)))
        self.assertAlmostEqual(s['range_m'], -carry.INSERT_X)
        self.assertAlmostEqual(s['lateral_m'], carry.INSERT_Y)
        self.assertAlmostEqual(math.radians(s['tol_yaw_deg']), .0524, places=12)
        self.assertAlmostEqual(s['tol_lat_m'], .03)
        self.assertAlmostEqual(s['tol_range_m'], .05)

    def test_rejects_bad_specs(self):
        base = dict(nav.ONE_SPEC_DEFAULT)
        missing = dict(base)
        del missing['tol_yaw_deg']
        bad = [missing, dict(base, foo=1), dict(base, range_m=2.0), dict(base, lateral_m=float('nan')),
               dict(base, heading_deg=5.0), dict(base, range_m='0.5'), dict(base, tol_lat_m=True),
               dict(base, tol_lat_m=0.08), dict(base, tol_range_m=0.08), dict(base, range_m=1e400)]
        for obj in bad:
            with self.assertRaises(ValueError, msg=str(obj)):
                self._load_text(self._dump(obj))

    def test_rejects_duplicate_keys(self):
        text = '{"range_m": 0.51, "range_m": 0.40, "lateral_m": 0.0725, "heading_deg": 0, "tol_range_m": 0.05, "tol_lat_m": 0.03, "tol_yaw_deg": 3.0}'
        with self.assertRaises(ValueError):
            self._load_text(text)


class YawSteps(unittest.TestCase):
    def test_small_error_stops(self):
        self.assertEqual(nav.yaw_reference_correction(0.9)[0], 0.)

    def test_step_is_capped_per_update(self):
        step, why = nav.yaw_reference_correction(-12.)
        self.assertEqual(step, -5.)
        self.assertEqual(why, 'step')

    def test_total_cap_is_net_and_direction_aware(self):
        step, _ = nav.yaw_reference_correction(-3., applied_deg=4.)   # net +4 towards -3: step -3 gives net +1
        self.assertAlmostEqual(step, -3.)
        step, _ = nav.yaw_reference_correction(3., applied_deg=4.)    # only 1 deg of cap left in this direction
        self.assertAlmostEqual(step, 1.)
        step, why = nav.yaw_reference_correction(3., applied_deg=5.)
        self.assertEqual(step, 0.)
        self.assertIn('cap', why)

    def test_updates_and_nan(self):
        step, why = nav.yaw_reference_correction(-3., updates=3)
        self.assertEqual(step, 0.)
        self.assertIn('exhausted', why)
        self.assertEqual(nav.yaw_reference_correction(float('nan'))[0], 0.)
        self.assertEqual(nav.yaw_reference_correction(-3., applied_deg=float('nan'))[0], 0.)


class FreshBaseFit(unittest.TestCase):
    def test_gate_limits(self):
        self.assertTrue(pg.fresh_fit(0.5, 3.0, 0.3)[0])
        self.assertFalse(pg.fresh_fit(0.51, 0., 0.)[0])
        self.assertFalse(pg.fresh_fit(0., 3.1, 0.)[0])
        self.assertFalse(pg.fresh_fit(0., 0., 0.31)[0])

    def test_negative_and_nan_fail(self):
        self.assertFalse(pg.fresh_fit(-0.1, 0., 0.)[0])
        self.assertFalse(pg.fresh_fit(0., -50., 0.)[0])
        self.assertFalse(pg.fresh_fit(0., 0., -20.)[0])
        self.assertFalse(pg.fresh_fit(float('nan'), float('nan'), float('nan'))[0])


class HoldJudge(unittest.TestCase):
    def test_short_hold_refused(self):
        s = [(0., 0., 0., 0.), (9.0, 0., 0., 0.)]
        self.assertFalse(pg.hold_judge(s, .05, .03, .0524)['ok'])

    def test_one_sample_is_a_wait_reason(self):
        r = pg.hold_judge([(0., 0., 0., 0.)], .05, .03, .0524)
        self.assertFalse(r['ok'])
        self.assertTrue(r['reason'].startswith('fewer'))

    def test_window_scored_at_end_and_motion_reported(self):
        s = [(0., 0.02, 0., 0.), (5., 0.0, 0.01, 0.), (10., 0.001, 0.001, 0.0)]
        r = pg.hold_judge(s, .05, .03, .0524)
        self.assertTrue(r['ok'])
        self.assertAlmostEqual(r['motion']['range_mm'], 20.0)
        bad = [(0., 0., 0., 0.), (10., 0.0, 0.04, 0.)]
        self.assertFalse(pg.hold_judge(bad, .05, .03, .0524)['ok'])



class Sanitizer(unittest.TestCase):
    """TRIM_ONE_NEW (b, revised): lateral always 0; a request is admitted only with a forward (0.20) or turn (0.30) component
    at its threshold, otherwise the whole request is 0."""

    def test_admission(self):
        cases = [((0.15, 0.0, 0.20), (0., 0., 0.)),           # no component at threshold: whole request zero
                 ((0.21, 0.10, 0.05), (0.21, 0., 0.05)),      # walking: forward at threshold, small turn passes, lateral dropped
                 ((0.0, 0.30, 0.0), (0., 0., 0.)),            # lateral alone never passes
                 ((0.15, 0.0, 0.31), (0.15, 0., 0.31)),       # a turn at threshold admits the request
                 ((-0.21, 0.2, -0.04), (-0.21, 0., -0.04)),
                 ((float('nan'), 0., 0.3), (0., 0., 0.))]
        for cmd, want in cases:
            np.testing.assert_allclose(nav.one_sanitize(cmd), want, err_msg=str(cmd))

    def test_every_destination_command_goes_through_the_sanitizer(self):
        # AST check: DestApproach issues network.command only inside _cmd (the single sanitizing call site).
        import ast
        import inspect
        tree = ast.parse(inspect.getsource(nav))
        for node in ast.walk(tree):
            if isinstance(node, ast.ClassDef) and node.name == 'DestApproach':
                for fn in node.body:
                    if not isinstance(fn, ast.FunctionDef):
                        continue
                    for sub in ast.walk(fn):
                        if isinstance(sub, ast.Call) and isinstance(sub.func, ast.Attribute) and sub.func.attr == 'command' \
                                and isinstance(sub.func.value, ast.Attribute) and sub.func.value.attr == 'network':
                            self.assertEqual(fn.name, '_cmd', 'direct network.command in %s' % fn.name)


class RetryClockAndCap(unittest.TestCase):
    def _dest(self):
        d = object.__new__(nav.DestApproach)
        d.retry_log, d.reason, d.retries, d.MAX_RETRIES = [], None, 0, 5
        d.range, d.goal = 0.80, np.array([-0.51, 0.0])
        return d

    def test_retry_clock_restarts_without_floor(self):
        d = self._dest()
        self.assertFalse(d._one_lim_check(1.0))              # first walk tick: clock floored at 5.6 s
        self.assertAlmostEqual(d._one_lim, max(5.6, nav.one_walk_limit(1.0, 0.29)))
        d.retries = 1
        d.range = 0.60                                       # ex = 0.09 m
        d._one_lim_check(10.0)
        self.assertAlmostEqual(d._one_lim, nav.one_walk_limit(10.0, 0.09))   # no floor after a retry
        self.assertFalse(d._one_lim_check(10.5))

    def test_retry_count_capped_at_one(self):
        # One retry under the flag until a retry is shown to keep the grip (brief item 2).
        from unittest import mock
        d = self._dest()
        with mock.patch.object(nav, 'ONE_NEW', True):
            self.assertEqual(nav.ONE_MAX_RETRIES, 1)
            d.retries = 0
            self.assertTrue(d._can_retry())
            d.retries = 1
            self.assertFalse(d._can_retry())

    def test_whole_approach_capped_at_sixty_seconds(self):
        d = self._dest()
        d._one_lim_check(0.0)
        self.assertTrue(d._one_lim_check(61.0))
        self.assertIn('60 s', d.reason)


class SettleAndBrake(unittest.TestCase):
    def test_brake_lead_is_the_measured_stop_start_value(self):
        self.assertAlmostEqual(nav.ONE_STOP_DIST_M, 0.096)
        self.assertGreater(nav.ONE_STOP_DIST_M, 0.06)   # the old lead (0.06) stopped 0.11 m short of the goal-plus-lead point


if __name__ == '__main__':
    unittest.main()
