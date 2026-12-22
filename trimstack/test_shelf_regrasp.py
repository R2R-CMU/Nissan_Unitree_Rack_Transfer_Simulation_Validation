"""Dev flag shelf_regrasp (default off): shelf-supported stroke, release, SONIC step back and regrasp.
Run: python -m unittest trimstack.test_shelf_regrasp"""
import inspect
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from . import engine, policy, shelf_regrasp as S
from .job import ROOT
from .motion import observe_qpos
from .unloaded import sonic
from .vision_pulled import estimate_pulled


class TestDefaultOff(unittest.TestCase):
    def test_run_policy_and_mission_default_none(self):
        for fn in (policy.run_policy, policy.Mission.__init__):
            self.assertIsNone(inspect.signature(fn).parameters['shelf'].default)

    def test_mission_without_flag_builds_docked_controller(self):
        order = dict(source='S07', destination='D01', part='part2')
        lib = dict(count=0, part_id='part2', candidates=[])
        m = policy.Mission(ROOT, order, lib)
        self.assertIs(type(m.pick), policy.Controller)

    def test_mission_refuses_walk_with_flag(self):
        order = dict(source='S07', destination='D01', part='part2')
        lib = dict(count=0, part_id='part2', candidates=[])
        with self.assertRaises(ValueError):
            policy.Mission(ROOT, order, lib, weights='w', shelf=dict(weights='w', bank=[]))

    def test_settings_unchanged(self):
        self.assertEqual(set(policy.settings_for({})), {'relook', 'relook_max', 'index_clear'})
        self.assertNotIn('shelf_regrasp', policy.settings_for({'shelf_regrasp': True}))

    def test_driver_refuses_flag(self):
        src = (Path(__file__).resolve().parents[1] / 'validation/december/heldout611/driver.py').read_text()
        self.assertIn("need('shelf_regrasp' not in cfg", src)

    def test_engine_tick_budget_and_guard_are_flag_gated(self):
        src = inspect.getsource(engine.simulate)
        self.assertIn("70000 if shelf else 22500", src)
        self.assertIn("shelf=bool(config.get('shelf_regrasp',False))", src)
        self.assertIn("raise ValueError('shelf_regrasp is docked", src)


class TestStroke1Set(unittest.TestCase):
    """Dev flag stroke-1 set (default off): replaces the library at stroke 1 only."""
    order = dict(source='S07', destination='D01', part='part2')
    cand = dict(id='a', T_part_hand=np.eye(4).tolist(), open={}, close={}, validated=False, sort_score=1.)

    def _make(self, **kw):
        lib = dict(count=7, part_id='part2', candidates=[dict(self.cand, id='lib')])
        with tempfile.TemporaryDirectory() as w:
            return lib, S.ShelfRegrasp(ROOT, self.order, lib, None, w, [dict(self.cand, id='bank')], **kw)

    def test_default_keeps_the_library_for_both_strokes(self):
        self.assertIsNone(inspect.signature(S.ShelfRegrasp.__init__).parameters['stroke1'].default)
        lib, p = self._make()
        self.assertIs(p.lib, lib)
        self.assertIs(p.stroke2_lib, lib)
        self.assertNotIn('stroke1_set', p.info)

    def test_set_replaces_stroke_one_only(self):
        lib, p = self._make(stroke1=[dict(self.cand, id='s1')])
        self.assertEqual([c['id'] for c in p.lib['candidates']], ['s1'])
        self.assertIs(p.stroke2_lib, lib)
        self.assertEqual(p.info['stroke1_set'], 1)
        self.assertIn('rank(self.stroke2_lib', inspect.getsource(S.ShelfRegrasp._plan_next_impl))

    def test_ranking_routes_by_stage(self):
        from unittest import mock
        seen = []

        def fake_rank(library, T, limit=5, **kw):
            seen.append([c['id'] for c in library['candidates']])
            raise StopIteration
        lib, p = self._make(stroke1=[dict(self.cand, id='s1')])
        for state in ('observe 2', 'observe 3'):
            p.state = state
            with mock.patch.object(S, 'rank', fake_rank), self.assertRaises(StopIteration):
                p._plan_next(np.eye(4), None, None)
        self.assertEqual(seen, [['lib'], ['bank']])
        self.assertIn('rank(self.lib', inspect.getsource(policy.Controller.observe))   # stroke 1 ranks self.lib

    def test_set_validation(self):
        with self.assertRaises(ValueError):
            self._make(stroke1=[])
        with self.assertRaises(ValueError):
            self._make(stroke1=[{'id': 'x'}])

    def test_mission_and_engine_wiring_are_flag_gated(self):
        self.assertIn("stroke1=shelf.get('stroke1')", inspect.getsource(policy.Mission.__init__))
        src = inspect.getsource(engine.simulate)
        self.assertIn("if config.get('stroke1_set'):", src)
        self.assertIn("raise ValueError('stroke1_set needs shelf_regrasp')", src)
        self.assertIn("s1.get('slot')!=slot", src)
        self.assertNotIn('stroke1_set', policy.settings_for({'stroke1_set': True}))


class TestForkVariant(unittest.TestCase):
    """Dev engine-fork evaluator (NOTES 36): absent by default; keeps only the forced regrasp variant."""

    def test_default_off_and_validation(self):
        from unittest import mock
        order = dict(source='S07', destination='D01', part='part2')
        lib = dict(count=0, part_id='part2', candidates=[])
        with tempfile.TemporaryDirectory() as w, mock.patch.dict('os.environ', {}, clear=False):
            import os
            os.environ.pop('TRIM_FORK_VARIANT', None)
            self.assertIsNone(S.ShelfRegrasp(ROOT, order, lib, None, w, []).fork_variant)
            os.environ['TRIM_FORK_VARIANT'] = 'yaw'
            with self.assertRaises(ValueError):
                S.ShelfRegrasp(ROOT, order, lib, None, w, [])
            os.environ['TRIM_FORK_VARIANT'] = '0.30'
            p = S.ShelfRegrasp(ROOT, order, lib, None, w, [])
            self.assertEqual((p.fork_variant, p.info['fork_variant']), ('0.30', '0.30'))

    def test_filter(self):
        from types import SimpleNamespace
        from unittest import mock
        v3 = dict(torso=[-.3, 0., -.2], lat_m=0.)
        v4 = dict(torso=[-.4, 0., -.2], lat_m=0.)
        self.assertEqual([S._fork_key(v) for v in (None, v3, v4)], ['default', '0.30', '0.40'])
        for forced, want in ((None, [None, v3, v4]), ('default', [None]), ('0.40', [v4])):
            seen = []

            def plan_clear(T, options, q, kw):
                seen.append(kw['body_clear'])
                return None, [], None
            fake = SimpleNamespace(fork_variant=forced, _body_clear_variants=lambda T, q: [v3, v4],
                                   _plan_clear=plan_clear, _record=lambda **kw: None)
            S.ShelfRegrasp._plan_variants(fake, np.eye(4), [], None, {}, 'regrasp')
            self.assertEqual(seen, want)

            seen = []
            fake = SimpleNamespace(fork_variant='0.40', _body_clear_variants=lambda T, q: [v3, v4],
                                   _plan_clear=lambda T, o, q, kw: seen.append(kw['body_clear']) or (None, [], None),
                                   _record=lambda **kw: None)
            S.ShelfRegrasp._plan_variants(fake, np.eye(4), [], None, {'insert_pull_m': .3}, 'stroke 2')
            self.assertEqual(seen, [None])        # stroke 2 is never forced

    def test_budget_event_goes_through_the_real_record(self):
        # regression (55.17e): the budget record once passed state=, which collides with _record's own state key
        import time
        from types import SimpleNamespace
        fake = SimpleNamespace(t=0., state='observe 3', log=[], info={}, fork_variant=None,
                               _body_clear_variants=lambda T, q: [{'torso': (0.1, 0.), 'lat_m': 0.}],
                               _plan_clear=lambda T, o, q, kw: (None, [], None), _plan_deadline=time.perf_counter() - 1.)
        fake._record = lambda **kw: S.ShelfRegrasp._record(fake, **kw)
        best, rej = S.ShelfRegrasp._plan_variants(fake, np.eye(4), [], None, {}, 'regrasp')
        ev = [e for e in fake.log if e.get('event') == 'plan time budget']
        self.assertEqual(len(ev), 1)
        self.assertEqual(ev[0]['state'], 'observe 3')

    def test_plan_budget_refuses_without_searching(self):
        # Planning time budget (NOTES 55.17c): an expired tick deadline refuses the plan with a reason, and the planner
        # is not called at all; a deadline in the future searches as before.
        import time
        from types import SimpleNamespace
        from unittest import mock
        seen = []
        def plan_clear(T, options, q, kw):
            seen.append(1)
            return None, [], None
        fake = SimpleNamespace(fork_variant=None, _body_clear_variants=lambda T, q: [{'torso': (0.1, 0.), 'lat_m': 0.}],
                               _plan_clear=plan_clear, _record=lambda **kw: None, _plan_deadline=time.perf_counter() - 1.)
        best, rej = S.ShelfRegrasp._plan_variants(fake, np.eye(4), [], None, {}, 'regrasp')
        self.assertIsNone(best)
        self.assertEqual(seen, [])
        self.assertIn('planning budget exceeded (time)', rej[0]['reason'])
        # the deterministic limit: a count over MAX_PLAN_CALLS refuses even with no wall-clock deadline
        seen.clear()
        fake._plan_deadline = float('inf')
        fake._plan_calls = S.MAX_PLAN_CALLS + 1
        best, rej = S.ShelfRegrasp._plan_variants(fake, np.eye(4), [], None, {}, 'regrasp')
        self.assertIsNone(best)
        self.assertEqual(seen, [])
        self.assertIn('planning budget exceeded (calls)', rej[0]['reason'])
        fake._plan_deadline = time.perf_counter() + 1000.
        fake._plan_calls = 0
        S.ShelfRegrasp._plan_variants(fake, np.eye(4), [], None, {}, 'regrasp')
        self.assertTrue(len(seen) >= 1)

    def test_forced_pick_matches_unforced_best(self):
        from types import SimpleNamespace
        v3a = dict(torso=[-.3, 0., -.2], lat_m=-.02)
        v3b = dict(torso=[.3, 0., -.2], lat_m=.02)
        v4 = dict(torso=[-.4, 0., -.2], lat_m=0.)
        dist = {None: None, id(v3a): 10., id(v3b): 12., id(v4): 8.}

        def plan_clear(T, options, q, kw):
            v = kw['body_clear']
            return (None, [{'id': 'c', 'reason': 'refused'}], None) if v is None else ('pick%d' % dist[id(v)], [],
                                                                                        dist[id(v)])
        out = {}
        for forced in (None, '0.30', '0.40', 'default'):
            fake = SimpleNamespace(fork_variant=forced, _body_clear_variants=lambda T, q: [v3a, v3b, v4],
                                   _plan_clear=plan_clear, _record=lambda **kw: None)
            out[forced] = S.ShelfRegrasp._plan_variants(fake, np.eye(4), [], None, {}, 'regrasp')
        self.assertEqual(out[None][0], out['0.30'][0])          # recorded best is 0.30 (12 mm): forced 0.30 agrees
        self.assertEqual(out['0.30'][0][1], 'body-clear yaw 0.30 lat 0.020')
        self.assertEqual(out['0.40'][0][0], 'pick8')
        self.assertIsNone(out['default'][0])
        self.assertTrue(out['default'][1])                       # refusal kept, so the re-centre can still trigger

    def test_forced_variant_unavailable(self):
        from types import SimpleNamespace
        events = []
        fake = SimpleNamespace(fork_variant='0.30', _body_clear_variants=lambda T, q: [],
                               _plan_clear=lambda *a: self.fail('nothing to plan'),
                               _record=lambda **kw: events.append(kw))
        best, rej = S.ShelfRegrasp._plan_variants(fake, np.eye(4), [], None, {}, 'regrasp')
        self.assertIsNone(best)
        self.assertEqual(rej[0]['reason'], 'fork variant unavailable')
        self.assertEqual(events[0]['event'], 'fork variant unavailable')


class TestRegraspRecentre(unittest.TestCase):
    """Dev flag regrasp_recentre (NOTES 38): absent by default; default plan alone first, re-centre before variants."""

    def test_default_off_and_validation(self):
        order = dict(source='S07', destination='D01', part='part2')
        lib = dict(count=0, part_id='part2', candidates=[])
        with tempfile.TemporaryDirectory() as w:
            p = S.ShelfRegrasp(ROOT, order, lib, None, w, [])
            self.assertIsNone(p.regrasp_recentre)
            self.assertNotIn('regrasp_recentre', p.info)
            with self.assertRaises(ValueError):
                S.ShelfRegrasp(ROOT, order, lib, None, w, [], regrasp_recentre='yes')
            self.assertEqual(S.ShelfRegrasp(ROOT, order, lib, None, w, [], regrasp_recentre='always').info['regrasp_recentre'],
                             'always')

    def test_default_only(self):
        from types import SimpleNamespace
        seen = []
        v3 = dict(torso=[-.3, 0., -.2], lat_m=0.)
        fake = SimpleNamespace(fork_variant=None, _body_clear_variants=lambda T, q: [v3],
                               _plan_clear=lambda T, o, q, kw: seen.append(kw['body_clear']) or (None, [{'id': 'c', 'reason': 'r'}], None),
                               _record=lambda **kw: None)
        S.ShelfRegrasp._plan_variants(fake, np.eye(4), [], None, {}, 'regrasp', default_only=True)
        self.assertEqual(seen, [None])

    def _plan_next(self, mode, default_ok, recentre_ok=True, diag=None, recentred=False, steps=1, state='observe 3'):
        from types import SimpleNamespace
        from unittest import mock
        calls, events = [], []

        def plan_variants(T, options, q, kw, nxt, default_only=False):
            calls.append(('plan', default_only))
            if default_only:
                return ((SimpleNamespace(candidate={'id': 'c'}, arm=SimpleNamespace(entry_offset=None)), 'default', .02)
                        if default_ok else None), ([] if default_ok else [{'id': 'c', 'reason': 'support'}])
            return (SimpleNamespace(candidate={'id': 'c'}, arm=SimpleNamespace(entry_offset=None)), 'body-clear', .02), []

        def recentre(joints, T, options, kw, default_first=False):
            calls.append(('recentre', default_first))
            return recentre_ok
        fake = SimpleNamespace(state=state, bank={'candidates': []}, stroke2_lib={'candidates': []}, diag=diag,
                               clearance=object(), info={}, regrasp_recentre=mode, support_recentred=recentred,
                               steps=steps, _plan_variants=plan_variants, _step_again=lambda j: False,
                               _support_recentre=recentre, _record=lambda **kw: events.append(kw),
                               _stop=lambda r: calls.append(('stop', r)), _begin_end_look=lambda q, T: False,
                               _recentre_due=lambda rej: False)
        with mock.patch.object(S, 'rank', lambda lib, T, limit: []):
            S.ShelfRegrasp._plan_next_impl(fake, np.eye(4), np.zeros(50), None)
        return calls, fake

    def test_plan_next_flow(self):
        calls, f = self._plan_next(None, False)
        self.assertEqual(calls, [('plan', False)])                         # flag off: unchanged single call
        calls, f = self._plan_next('refused', True)
        self.assertEqual((calls, f.state), ([('plan', True)], 'regrasp'))   # measured default kept, no re-centre
        calls, f = self._plan_next('refused', False)
        self.assertEqual(calls, [('plan', True), ('recentre', True)])
        self.assertTrue(f.support_recentred)
        calls, f = self._plan_next('always', True)
        self.assertEqual(calls, [('plan', True), ('recentre', True)])
        calls, f = self._plan_next('always', True, recentre_ok=False)      # no fraction plans: measured default kept
        self.assertEqual((calls, f.state, f.info['plan_variant']), ([('plan', True), ('recentre', True)], 'regrasp', 'default'))
        calls, f = self._plan_next('refused', False, recentre_ok=False)    # then the variants from the measured stance
        self.assertEqual((calls[-1], f.info['plan_variant']), (('plan', False), 'body-clear'))
        calls, f = self._plan_next('always', False, diag='slow')           # diagnosis set: flag inactive
        self.assertEqual(calls, [('plan', False)])
        for kw in (dict(recentred=True), dict(steps=S.MAX_STEPS), dict(state='observe 2')):
            calls, f = self._plan_next('always', False, **kw)              # already re-centred / no moves left / stroke 2
            self.assertEqual(calls, [('plan', False)], kw)

    def test_fork_combination_refused(self):
        from unittest import mock
        order = dict(source='S07', destination='D01', part='part2')
        lib = dict(count=0, part_id='part2', candidates=[])
        with tempfile.TemporaryDirectory() as w, mock.patch.dict('os.environ', {'TRIM_FORK_VARIANT': '0.30'}):
            with self.assertRaises(ValueError):
                S.ShelfRegrasp(ROOT, order, lib, None, w, [], regrasp_recentre='refused')
        with tempfile.TemporaryDirectory() as w, mock.patch.dict('os.environ', {'TRIM_FORK_VARIANT': 'default'}):
            S.ShelfRegrasp(ROOT, order, lib, None, w, [], regrasp_recentre='refused')

    def test_support_recentre_default_first_order(self):
        from types import SimpleNamespace
        from unittest import mock
        import trimstack.approach_align as AA
        seen = []

        def plan_variants(T, options, q, kw, nxt, default_only=False):
            seen.append(default_only)
            return None, [{'id': 'c', 'reason': 'support'}]
        fake = SimpleNamespace(hold=SimpleNamespace(arm=SimpleNamespace(bank=lambda path: ([path[-1]], [np.zeros(43)]))),
                               _q=lambda j: np.zeros(50), _recentre=lambda q, force: np.array([.02, 0.]),
                               _plan_variants=plan_variants, _record=lambda **kw: None)
        with mock.patch.object(AA, '_plan', lambda arm, q, goal: [q, goal]):
            self.assertFalse(S.ShelfRegrasp._support_recentre(fake, None, np.eye(4), [], {}, default_first=True))
            self.assertEqual(seen, [True] * len(S.SUPPORT_RECENTRE) + [False] * len(S.SUPPORT_RECENTRE))
            seen.clear()
            S.ShelfRegrasp._support_recentre(fake, None, np.eye(4), [], {})
            self.assertEqual(seen, [False] * len(S.SUPPORT_RECENTRE))


class TestRelease2Relax(unittest.TestCase):
    """Dev flag release2_relax (NOTES 40): absent by default; alternatives only after every release-2 retract is refused."""

    def test_default_off_and_validation(self):
        order = dict(source='S07', destination='D01', part='part2')
        lib = dict(count=0, part_id='part2', candidates=[])
        with tempfile.TemporaryDirectory() as w:
            p = S.ShelfRegrasp(ROOT, order, lib, None, w, [])
            self.assertFalse(p.release2_relax)
            self.assertNotIn('release2_relax', p.info)
            with self.assertRaises(ValueError):
                S.ShelfRegrasp(ROOT, order, lib, None, w, [], release2_relax='yes')
            self.assertTrue(S.ShelfRegrasp(ROOT, order, lib, None, w, [], release2_relax=True).info['release2_relax'])

    def _arm(self, ok):
        from types import SimpleNamespace
        calls = []

        def solve(seed, xyz, R):
            calls.append((np.asarray(xyz).copy(), np.asarray(R).copy()))
            if not ok(xyz, R):
                raise S.Unreachable('wrist IK')
            q = np.asarray(seed, float).copy()
            q[:3] = xyz
            return q
        return SimpleNamespace(solve=solve, bank=lambda track: None), calls

    def test_order_and_label(self):
        R = np.eye(3)
        # Fixed-orientation retracts all fail; any re-oriented target passes.
        arm, calls = self._arm(lambda xyz, Rk: not np.allclose(Rk, R) or np.allclose(xyz, [0., 0., 0.]))
        near = lambda q: .01
        with self.assertRaises(S.Unreachable):
            S.ShelfRegrasp._retract(arm, np.zeros(50), np.zeros(3), R, near)
        n_plain = len(calls)
        calls.clear()
        track, back_m, raise_m, first = S.ShelfRegrasp._retract(arm, np.zeros(50), np.zeros(3), R, near, relax=True)
        self.assertEqual((back_m, raise_m, first), (S.RETRACT_M, S.RAISE_M[0], (True, 'roty+0.15')))
        self.assertGreaterEqual(len(calls), n_plain)                  # every plain kind is tried first
        self.assertTrue(all(np.allclose(Rk, R) for _, Rk in calls[:n_plain]))
        # The rotation ramps in over the straight-back part and is then held.
        Rend = S._axis_rot(R[:, 1], .15) @ R
        self.assertTrue(np.allclose(calls[-1][1], Rend))
        self.assertTrue(np.allclose(calls[n_plain][1], R))           # u = 0 at the first waypoint

    def test_lateral_last_and_release1_untouched(self):
        R = np.eye(3)
        arm, calls = self._arm(lambda xyz, Rk: np.allclose(Rk, R) and xyz[1] < -1e-6 or np.allclose(xyz, 0.))
        track, back_m, raise_m, first = S.ShelfRegrasp._retract(arm, np.zeros(50), np.zeros(3), R, lambda q: .01, relax=True)
        self.assertEqual(first, (True, 'lat-0.01'))
        self.assertAlmostEqual(track[-1][1], -.01)
        arm, calls = self._arm(lambda xyz, Rk: np.allclose(Rk, R) and np.allclose(xyz, 0.))
        with self.assertRaises(S.Unreachable):                       # release 1 (near None): no alternatives
            S.ShelfRegrasp._retract(arm, np.zeros(50), np.zeros(3), R, None, relax=True)
        self.assertTrue(all(np.allclose(Rk, R) for _, Rk in calls))

    def test_policy_inputs_only(self):
        """Leakage: the release-2 retract (and its alternatives) is planned from the policy's own state only: base from
        the stance estimate (nom), pelvis orientation from the gyro-integrated IMU estimate, encoder joints."""
        from types import SimpleNamespace
        from unittest import mock
        seen = {}
        nom = np.zeros(50); nom[:3] = [-.5, 1.18, .78]; nom[3] = 1.
        imu = np.array([.99, 0., 0., .1]) / np.linalg.norm([.99, 0., 0., .1])
        joints = np.linspace(-.1, .1, 43)

        def retract(arm, q, p0, R, near=None, **kw):
            seen['retract_q'], seen['relax'] = q.copy(), kw.get('relax', False)
            raise S.Unreachable('wrist IK')

        def hand(arm, q):
            seen['hand_q'] = q.copy()
            return np.zeros(3), np.eye(3)
        part = SimpleNamespace(min_signed=lambda pts, sign_lo=0.: .006)
        clear = SimpleNamespace(part=part, _points=lambda q, g: [(None, np.zeros((1, 3)))], hand_geoms=None)
        arm = SimpleNamespace(ctx=None, solve=lambda seed, xyz, R: np.asarray(seed, float).copy(),
                              bank=lambda *a: (None, None), fingers_q=lambda spec: np.zeros(7))
        fake = SimpleNamespace(pick=SimpleNamespace(arm=arm, candidate={'T_part_hand': np.eye(4).tolist(), 'open': {}}),
                               nom=nom, imu=imu, state='release 2', clearance=clear, release2_relax=True,
                               _hand=hand, _retract=retract, _stop=lambda r: seen.setdefault('stop', r),
                               root=ROOT, slot='S07')
        fake._q = lambda j: S.ShelfRegrasp._q(fake, j)
        S.ShelfRegrasp._begin_release(fake, joints)
        for k in ('hand_q', 'retract_q'):
            self.assertTrue(np.allclose(seen[k][3:7], imu), k)
            self.assertTrue(np.allclose(seen[k][:3], nom[:3]), k)
        self.assertTrue(np.allclose(seen['hand_q'][7:], joints))
        self.assertTrue(seen['relax'])
        self.assertTrue(seen['stop'].startswith('release blocked'))

    def test_relaxed_logged_and_refusal_reason(self):
        R = np.eye(3)
        arm, calls = self._arm(lambda xyz, Rk: np.allclose(xyz, 0.))
        with self.assertRaises(S.Unreachable) as cm:
            S.ShelfRegrasp._retract(arm, np.zeros(50), np.zeros(3), R, lambda q: .01, relax=True)
        self.assertEqual(str(cm.exception), 'wrist IK; relaxed alternatives also refused')
        with self.assertRaises(S.Unreachable) as cm:
            S.ShelfRegrasp._retract(arm, np.zeros(50), np.zeros(3), R, lambda q: .01)
        self.assertEqual(str(cm.exception), 'wrist IK')
        # Intermediate ramp value: waypoint 1 of the first alternative is 0.03 rad about hand y.
        arm, calls = self._arm(lambda xyz, Rk: not np.allclose(Rk, R) or np.allclose(xyz, [0., 0., 0.]))
        S.ShelfRegrasp._retract(arm, np.zeros(50), np.zeros(3), R, lambda q: .01, relax=True)
        rots = [Rk for _, Rk in calls if not np.allclose(Rk, R)]
        self.assertTrue(np.allclose(rots[0], S._axis_rot(R[:, 1], .03) @ R))


class TestBoardRank(unittest.TestCase):
    """Stroke-1 board ranking (dev flag shelf_regrasp only): absent by default; the scored Pick is executed."""

    def _run(self, scores, limit=6, n=4):
        from types import SimpleNamespace
        from unittest import mock
        made = []

        class FakePick:
            def __init__(self, root, slot, T, cands, **kw):
                self.candidate = cands[0] if cands else None
                self.rejected = []
                self.arm, self.initial_qpos, self.path, self.kw = SimpleNamespace(ctx=None), np.zeros(50), [], kw
                made.append(self)
        fake = SimpleNamespace(root=ROOT, slot='S07', board_rank=limit, info={})
        opts = [{'id': 'c%d' % k} for k in range(n)]
        it = iter(scores)
        with mock.patch.object(policy, 'Pick', FakePick), \
                mock.patch.object(policy, 'board_clearance', lambda *a: (next(it), 'x')):
            p = policy.Controller._board_ranked(fake, np.eye(4), opts, dict(start=None))
        return p, made, fake.info

    def test_default_settings_have_no_board_rank(self):
        self.assertNotIn('board_rank', policy.settings_for({}))
        c = policy.Controller(ROOT, dict(source='S07', destination='D01', part='part2'),
                              dict(count=0, part_id='part2', candidates=[]))
        self.assertEqual(c.board_rank, 0)
        self.assertEqual(S.BOARD_RANK, 0)                 # off (NOTES 28)

    def test_constant_score_keeps_the_first_plan(self):
        p, made, info = self._run([.002] * 4)
        self.assertIs(p, made[0])
        self.assertEqual(p.candidate['id'], 'c0')
        self.assertEqual([e['chosen'] for e in info['board_rank']], [True, False, False, False])

    def test_largest_clearance_wins_and_is_the_scored_object(self):
        p, made, info = self._run([.001, .003, .003, .002])
        self.assertIs(p, made[1])                   # tie with c2: library order
        self.assertEqual(len(made), 4)              # four plans; the empty remainder is not planned
        self.assertEqual([e['clear_mm'] for e in info['board_rank']], [1., 3., 3., 2.])

    def test_refused_candidates_are_not_planned_again(self):
        from types import SimpleNamespace
        from unittest import mock
        seen = []

        class FakePick:
            def __init__(self, root, slot, T, cands, **kw):
                seen.append([c['id'] for c in cands])
                ok = [c for c in cands if c['id'] != 'bad']
                self.candidate = ok[0] if ok else None
                self.rejected = [{'id': 'bad', 'reason': 'wrist IK'}] if any(c['id'] == 'bad' for c in cands) else []
                self.arm, self.initial_qpos, self.path = SimpleNamespace(ctx=None), np.zeros(50), []
        fake = SimpleNamespace(root=ROOT, slot='S07', board_rank=6, info={})
        with mock.patch.object(policy, 'Pick', FakePick), mock.patch.object(policy, 'board_clearance', lambda *a: (.002, 'x')):
            policy.Controller._board_ranked(fake, np.eye(4), [{'id': i} for i in ('bad', 'a', 'b')], {})
        self.assertEqual(seen, [['bad', 'a', 'b'], ['b']])

    def test_limit_and_refusal(self):
        p, made, _ = self._run([.001, .004, .005], limit=2)
        self.assertEqual(len(made), 2)
        self.assertIs(p, made[1])
        p, made, info = self._run([], n=0)
        self.assertIsNone(p.candidate)
        self.assertNotIn('board_rank', info)


class TestSequenceConstants(unittest.TestCase):
    def test_s07_sequence(self):
        self.assertEqual(S.STROKES, (0.20, 0.30))
        self.assertAlmostEqual(S.STEP_BACK_M, .20)
        self.assertAlmostEqual(S.FINAL_PULL_M, .365)
        # Stroke 2 must stay on the short (no-turn) withdraw; the final pull takes the long-pull branch.
        self.assertLessEqual(S.STROKES[1], .30)
        self.assertGreater(S.FINAL_PULL_M, .30)

    def test_stow_is_sonic_home_right_arm_only(self):
        q = observe_qpos(ROOT, 'S07')
        out = S.stow_qpos(q)
        home = np.asarray(sonic.HOME)
        np.testing.assert_allclose(out[36:43], home[22:29])
        np.testing.assert_allclose(out[:36], q[:36])     # left arm keeps its posture
        np.testing.assert_allclose(out[43:], q[43:])
        left = np.full(7, .1)
        np.testing.assert_allclose(S.stow_qpos(q, left)[22:29], left)


class TestPartClearance(unittest.TestCase):
    """Robot links (not the right hand) against the estimated CAD along a planned path."""

    @classmethod
    def setUpClass(cls):
        from types import SimpleNamespace
        from .motion import Pick
        from .policy import cad_path
        q = observe_qpos(ROOT, 'S07')
        cls.hold = Pick(ROOT, 'S07', None, [], start=q)
        cls.pc = S.PartClearance(cls.hold.arm, cad_path(ROOT, 'S07'))
        cls.q = q
        cls.fake = SimpleNamespace(arm=cls.hold.arm, initial_qpos=q, candidate={'T_part_hand': np.eye(4).tolist()},
                                   path=cls.hold.path)

    def test_right_hand_excluded_and_robot_geoms_sampled(self):
        hand = lambda n: n.startswith('right_hand') or n == 'right_wrist_yaw_link'
        robot = {self.pc.names[g] for g, _ in self.pc.geoms}
        hands = {self.pc.names[g] for g, _ in self.pc.hand_geoms}
        self.assertTrue(robot and hands)
        self.assertFalse(any(hand(n) for n in robot))
        self.assertTrue(all(hand(n) for n in hands))
        self.assertIn('torso_link', robot)

    def test_far_part_passes_and_part_on_torso_fails(self):
        arm = self.hold.arm
        far = np.eye(4)
        far[:3, 3] = [2., 0., 1.]
        self.assertIsNone(self.pc.check(self.fake, far))
        arm.d.qpos[:] = self.q
        import mujoco as mj
        mj.mj_kinematics(arm.m, arm.d)
        on = np.eye(4)
        on[:3, 3] = arm.d.xpos[arm.m.body('torso_link').id]
        why = self.pc.check(self.fake, on)
        self.assertIsNotNone(why)
        self.assertIn('part clearance', why)


class TestBodyClear(unittest.TestCase):
    """Body-clearing regrasp: default-off planner setting, signed part distance, variants from the estimate."""

    def test_planner_default_off_and_validation(self):
        from .motion import Pick, check_body_clear
        self.assertIsNone(inspect.signature(Pick).parameters['body_clear'].default)
        self.assertIsNone(Pick(ROOT, 'S07', None, [], start=observe_qpos(ROOT, 'S07')).arm.body_clear)
        self.assertIsNone(check_body_clear(None))
        good = dict(torso=[-.3, 0., 0.], exit_torso=[-.5, 0., 0.], lat_m=.02, lat_frac=.15)
        self.assertEqual(check_body_clear(good)['lat_m'], .02)
        self.assertEqual(check_body_clear(dict(good, lat_m=-.02))['lat_m'], -.02)
        for bad in (dict(good, lat_m=.05), dict(good, lat_m=-.05), dict(good, lat_frac=0.),
                    dict(good, torso=[0., .6, 0.]), dict(good, exit_torso=[1.2, 0., 0.]),
                    dict(good, exit_torso=[0., 0.]), dict(good, torso=[np.nan, 0., 0.])):
            with self.assertRaises(ValueError):
                check_body_clear(bad)

    def test_part_sdf_sign_by_parity(self):
        from .policy import cad_path
        from .vision import _cad
        sdf = S.PartSDF(cad_path(ROOT, 'S07'))
        V, N, _ = _cad(cad_path(ROOT, 'S07'))
        rng = np.random.default_rng(3)
        for k in rng.choice(len(V), 20, replace=False):
            self.assertTrue(sdf.inside(V[k] - .001 * N[k]))
            self.assertFalse(sdf.inside(V[k] + .004 * N[k]))
            self.assertLess(sdf.min_signed((V[k] - .001 * N[k])[None]), S.PART_CLEAR_M)   # fails unsigned
            self.assertGreater(sdf.min_signed((V[k] + .012 * N[k])[None]), S.PART_CLEAR_M)
        self.assertEqual(sdf.min_signed(np.array([[5., 5., 5.]])), np.inf)

    def test_variants_turn_away_and_respect_slot_side(self):
        from types import SimpleNamespace
        from .motion import _layout
        slot = _layout(ROOT)[1]['S07']
        lo, hi = slot['pos'][1] - slot['size'][1] / 2, slot['pos'][1] + slot['size'][1] / 2
        g = np.mgrid[.1:.7:5j, 0:1:5j, 1.11:1.18:3j].reshape(3, -1).T
        box = np.c_[g[:, 0], lo + .035 + g[:, 1] * (hi - .010 - (lo + .035)), g[:, 2]]
        fake = SimpleNamespace(root=ROOT, slot='S07', clearance=SimpleNamespace(part=SimpleNamespace(V=box)))
        q = np.zeros(50)
        q[1] = slot['pos'][1] + .2           # pelvis on +y: move the part to -y, turn the waist negative
        v = S.ShelfRegrasp._body_clear_variants(fake, np.eye(4), q)
        self.assertEqual(len(v), len(S.BODY_CLEAR_YAW))
        self.assertTrue(all(x['torso'][0] < 0 and x['exit_torso'][0] < x['torso'][0] for x in v))
        self.assertAlmostEqual(v[0]['lat_m'], -S.BODY_CLEAR_LAT_MAX, places=6)   # 35 mm room on -y, capped
        q[1] = slot['pos'][1] - .2           # pelvis on -y: 10 mm room on +y, 5 mm kept
        v = S.ShelfRegrasp._body_clear_variants(fake, np.eye(4), q)
        self.assertTrue(all(x['torso'][0] > 0 for x in v))
        self.assertAlmostEqual(v[0]['lat_m'], .010 - S.SLOT_SIDE_MARGIN_M, places=6)


class TestHandTransit(unittest.TestCase):
    """Pre-grasp hand check and the dev entry option (default off)."""

    def test_entry_default_off_and_validation(self):
        from .motion import Pick
        q = observe_qpos(ROOT, 'S07')
        self.assertIsNone(inspect.signature(Pick).parameters['entry_offset_m'].default)
        self.assertIsNone(Pick(ROOT, 'S07', None, [], start=q).arm.entry_offset)
        self.assertIsNone(inspect.signature(Pick).parameters['grip_monitor'].default)
        self.assertIsNone(Pick(ROOT, 'S07', None, [], start=q).grip_monitor)
        with self.assertRaises(ValueError):
            Pick(ROOT, 'S07', None, [], start=q, grip_monitor='other')
        for bad in ([0., 0., .01], [0., 0., .2], [0., np.nan, .05], [0., .05]):
            with self.assertRaises(ValueError):
                Pick(ROOT, 'S07', None, [], start=q, entry_offset_m=bad)

    def test_hand_margin_only_pre_grasp_phases(self):
        from types import SimpleNamespace
        from .motion import Pick
        from .policy import cad_path
        q = observe_qpos(ROOT, 'S07')
        hold = Pick(ROOT, 'S07', None, [], start=q)
        pc = S.PartClearance(hold.arm, cad_path(ROOT, 'S07'))
        hold.arm.d.qpos[:] = q
        import mujoco as mj
        mj.mj_kinematics(hold.arm.m, hold.arm.d)
        on = np.eye(4)
        on[:3, 3] = hold.arm.d.xpos[hold.arm.hand]
        angles = np.repeat(hold.path[0][2][:1], S.ENTRY_FINAL + 3, 0)
        elsewhere = q.copy()
        elsewhere[7:] += .05                          # a start posture away from the checked waypoints
        pre = SimpleNamespace(arm=hold.arm, initial_qpos=elsewhere, path=[('align', .1, angles, None)])
        post = SimpleNamespace(arm=hold.arm, initial_qpos=elsewhere, path=[('guarded approach', .1, angles, None)])
        self.assertLess(pc.hand_margin(pre, on)[0], S.HAND_CLEAR_M)
        self.assertEqual(pc.hand_margin(post, on)[0], np.inf)
        # Waypoints at the measured start posture are not checked: the arm is already there.
        here = SimpleNamespace(arm=hold.arm, initial_qpos=q, path=[('align', .1, angles, None)])
        self.assertEqual(pc.hand_margin(here, on)[0], np.inf)
        # Without an entry, the last ENTRY_FINAL align waypoints (the final approach onto the pre-grasp) are not checked.
        last = SimpleNamespace(arm=hold.arm, initial_qpos=elsewhere,
                               path=[('align', .1, angles[:S.ENTRY_FINAL], None)])
        # The tail has the pre-grasp limit: it is reported exactly when the pose is deeper than PREGRASP_GRAZE_M.
        depth = pc.pregrasp_depth(SimpleNamespace(arm=hold.arm, initial_qpos=elsewhere,
                                                  path=[('guarded approach', .1, angles[:1], None)]), on)
        tail = pc.hand_margin(last, on)[0]
        self.assertEqual(tail == np.inf, depth >= -S.PREGRASP_GRAZE_M)
        more = SimpleNamespace(arm=hold.arm, initial_qpos=elsewhere,
                               path=[('align', .1, angles[:S.ENTRY_FINAL + 1], None)])
        self.assertLess(pc.hand_margin(more, on)[0], S.HAND_CLEAR_M)   # the waypoint before the tail is checked


class TestStrokeAndStance(unittest.TestCase):
    """Hand-rack clearance on the strokes, stop text, stance re-centring cap (dev flag shelf_regrasp only)."""

    def test_hand_rack_default_off_and_validation(self):
        from .motion import Pick
        self.assertIsNone(inspect.signature(Pick).parameters['hand_rack_clear_m'].default)
        self.assertNotIn('hand_rack_clear', policy.settings_for({}))
        q = observe_qpos(ROOT, 'S07')
        for bad in (0., -.001, .05):
            with self.assertRaises(ValueError):
                Pick(ROOT, 'S07', None, [], start=q, hand_rack_clear_m=bad)

    def test_stroke_plan_keeps_hand_rack_clearance(self):
        from .motion import Pick, dock_qpos, hand_rack_margin
        from .grasp_bench import Bench
        from .grasps import rank
        from .job import STORE
        lib_path = STORE / 'libraries' / 'part2.json'
        if not lib_path.is_file():
            self.skipTest('part2 library not in TRIM_RUNS')
        lib = json.loads(lib_path.read_text())
        b = Bench(ROOT, 'part2', spec={'source_slot': 'S07', 'setback_m': .006})
        T = b.T.copy()
        T[:3, 3] += np.asarray(b.slot['pos'], float)
        opts = rank(lib, T, limit=len(lib['candidates']))
        p = Pick(ROOT, 'S07', T, opts, start=dock_qpos(ROOT, 'S07'), insert_pull_m=.20,
                 hand_rack_clear_m=S.HAND_RACK_CLEAR_M)
        if p.candidate is not None:
            self.assertIsNone(hand_rack_margin(p.arm, p.arm.ctx['start'], p.path, S.HAND_RACK_CLEAR_M)[1])
        self.assertTrue(p.candidate is not None or any('hand-rack' in r['reason'] for r in p.rejected))
        # The check ignores phases outside HAND_RACK_PHASES and a box the hand does not approach.
        still = [('align', .1, p.path[0][2][:1], None), ('lift', .1, np.repeat(p.path[0][2][:1], 3, 0), None)]
        self.assertEqual(hand_rack_margin(p.arm, dock_qpos(ROOT, 'S07'), still, .005), (np.inf, None))

    def test_support_default_off_validation_and_sign(self):
        from types import SimpleNamespace
        from .motion import Pick, support_margin
        self.assertIsNone(inspect.signature(Pick).parameters['support_margin_m'].default)
        self.assertNotIn('support_margin', policy.settings_for({}))
        q = observe_qpos(ROOT, 'S07')
        for bad in (-.001, .09):
            with self.assertRaises(ValueError):
                Pick(ROOT, 'S07', None, [], start=q, support_margin_m=bad)
        hold = Pick(ROOT, 'S07', None, [], start=q)
        arm = hold.arm
        stand = [('align', .1, q[7:][arm.order][None], None)]
        inside, where = support_margin(arm, q, stand, None)
        self.assertGreater(inside, 0.)
        self.assertEqual(where, 'align')
        # A heavy part (CoM 1 m along the hand's +x) pulls the CoM outside the feet in the loaded phases only; a
        # one-waypoint lift is its start, where the part carries no mass yet.
        far = np.eye(4)
        far[:3, 3] = [-1., 0., 0.]
        ctx = dict(part=dict(mass_kg=200., com_m=[0., 0., 0.]), candidate=dict(T_part_hand=far.tolist()))
        self.assertEqual(support_margin(arm, q, stand, ctx)[0], inside)
        self.assertLess(support_margin(arm, q, [('withdraw', .1, q[7:][arm.order][None], None)], ctx)[0], 0.)
        self.assertEqual(support_margin(arm, q, [('lift', .1, q[7:][arm.order][None], None)], ctx)[0], inside)
        # Exact value against an independent calculation: rotated grasp, off-origin CAD CoM, light part, and the
        # middle of a three-waypoint lift (half the mass).
        import mujoco as mj
        from scipy.spatial import ConvexHull
        from scipy.spatial.transform import Rotation
        Tph = np.eye(4)
        Tph[:3, :3] = Rotation.from_euler('zyx', [.7, -.4, .2]).as_matrix()
        Tph[:3, 3] = [.05, -.12, .03]
        ctx = dict(part=dict(mass_kg=2., com_m=[.10, .02, -.03]), candidate=dict(T_part_hand=Tph.tolist()))
        a0 = q[7:][arm.order]
        lift3 = [('lift', .1, np.stack([a0, a0, a0]), None)]
        got = support_margin(arm, q, lift3, ctx)[0]
        d = mj.MjData(arm.m)
        d.qpos[:] = q
        mj.mj_forward(arm.m, d)
        H = np.linalg.inv(Tph)
        pc = d.xpos[arm.hand] + d.xmat[arm.hand].reshape(3, 3) @ (H[:3, :3] @ np.array([.10, .02, -.03]) + H[:3, 3])
        mr = sum(arm.m.body_mass[b] for b in range(arm.m.nbody) if arm.m.body_rootid[b] == arm.pelvis)
        rc = sum(arm.m.body_mass[b] * d.xipos[b] for b in range(arm.m.nbody) if arm.m.body_rootid[b] == arm.pelvis) / mr
        soles = [g for g in range(arm.m.ngeom) if arm.m.geom_bodyid[g] in arm.feet
                 and arm.m.geom_type[g] == mj.mjtGeom.mjGEOM_SPHERE]
        hull = ConvexHull(d.geom_xpos[soles, :2])
        want = []
        for w in (0., 1., 2.):          # lift waypoints carry 0, half and the full part mass
            c = (mr * rc + w * pc) / (mr + w)
            want.append(-np.max(hull.equations[:, :2] @ c[:2] + hull.equations[:, 2]))
        self.assertAlmostEqual(got, min(want), places=9)
        self.assertAlmostEqual(support_margin(arm, q, [('withdraw', .1, a0[None], None)], ctx)[0], want[2], places=9)
        self.assertNotAlmostEqual(want[2], inside, places=4)
        self.assertNotAlmostEqual(want[1], want[2], places=5)
        # A two-waypoint lift: the start carries no part mass, the end the full mass.
        self.assertAlmostEqual(support_margin(arm, q, [('lift', .1, np.stack([a0, a0]), None)], ctx)[0],
                               min(want[0], want[2]), places=9)

    def test_support_recentre(self):
        from types import SimpleNamespace
        from unittest import mock
        recs = []
        q = observe_qpos(ROOT, 'S07')
        plans = {.5: None, .75: ('pick', 'body-clear yaw -0.30 lat -0.025', .0197)}
        fake = SimpleNamespace(hold=SimpleNamespace(arm=SimpleNamespace(bank=lambda path: ([path], [path]))),
                               _q=lambda j: q.copy(), _recentre=lambda qq, force=False: np.array([-.05, .006]),
                               _record=lambda **k: recs.append(k), _executor=lambda q0, segs: segs,
                               state='observe 3', nom=q.copy())

        def variants(T, options, qa, kw, nxt):
            frac = round(float((qa[0] - q[0]) / -.05), 2)
            return plans.get(frac), [{'reason': 'support margin 30.0 mm in lift'}]
        fake._plan_variants = variants
        with mock.patch('trimstack.approach_align._plan', lambda arm, a, b: np.stack([a, b])):
            self.assertTrue(S.ShelfRegrasp._support_recentre(fake, np.zeros(43), np.eye(4), [], {}))
        self.assertEqual(fake.state, 'recentre')
        self.assertAlmostEqual(fake.nom[0], q[0] - .0375)
        self.assertEqual(recs[-1]['fraction'], .75)
        self.assertEqual(len(recs[-1]['tried']), 1)
        plans.clear()
        fake.state = 'observe 3'
        with mock.patch('trimstack.approach_align._plan', lambda arm, a, b: np.stack([a, b])):
            self.assertFalse(S.ShelfRegrasp._support_recentre(fake, np.zeros(43), np.eye(4), [], {}))
        self.assertEqual(fake.state, 'observe 3')
        self.assertIsNone(recs[-1]['fraction'])
        self.assertEqual(S.SUPPORT_RECENTRE, (.5, .75, 1.))

    def test_recentre_fires_on_any_refusal_once_within_the_move_limit(self):
        from types import SimpleNamespace
        due = S.ShelfRegrasp._recentre_due
        fake = SimpleNamespace(support_recentred=False, diag=None, steps=1)
        for reason in ('wrist IK', 'part clearance 9.3 mm: x', 'support margin 30.0 mm in lift'):
            self.assertTrue(due(fake, [{'reason': reason}]))
        self.assertFalse(due(fake, []))
        for k, v in (('support_recentred', True), ('diag', 'noexit'), ('steps', S.MAX_STEPS)):
            self.assertFalse(due(SimpleNamespace(**dict(vars(fake), **{k: v})), [{'reason': 'wrist IK'}]))

    def test_logged_clearance_is_json_safe(self):
        self.assertIsNone(S._finite(np.inf, 1000., 1))
        self.assertEqual(S._finite(.01234, 1000., 1), 12.3)
        json.dumps(dict(c=S._finite(np.inf, 1., 4)), allow_nan=False)

    def test_no_grasp_reason_names_the_checks(self):
        self.assertEqual(S.no_grasp_reason([]), 'no feasible grasp')
        self.assertEqual(S.no_grasp_reason([{'reason': 'hand-part clearance 3.9 mm: x'}, {'reason': 'wrist IK'}]),
                         'no feasible grasp with hand-part clearance')
        self.assertEqual(S.no_grasp_reason([{'reason': 'part clearance 9.9 mm: x'},
                                            {'reason': 'pre-grasp hand 3.0 mm inside the part'}]),
                         'no feasible grasp with robot-part, hand-part clearance')
        self.assertEqual(S.no_grasp_reason([{'reason': 'support margin 22.5 mm in withdraw'}]),
                         'no feasible grasp with support clearance')

    def test_recentre_off_by_default_and_capped_when_on(self):
        from types import SimpleNamespace
        from unittest import mock
        q = np.zeros(50)
        self.assertFalse(S.STANCE_RECENTRE)
        fake = SimpleNamespace(_feet_mid=lambda q: np.array([-.09, .02]), _dock_offset=lambda: np.zeros(2))
        self.assertTrue(np.array_equal(S.ShelfRegrasp._recentre(fake, q), np.zeros(2)))   # no pelvis move
        for want, cap in (([-.09, .02], True), ([-.03, .01], False)):
            fake = SimpleNamespace(_feet_mid=lambda q, w=want: np.asarray(w, float), _dock_offset=lambda: np.zeros(2))
            with mock.patch.object(S, 'STANCE_RECENTRE', True):
                shift = S.ShelfRegrasp._recentre(fake, q)
            if cap:
                self.assertAlmostEqual(float(np.linalg.norm(shift)), S.RECENTRE_MAX_M, places=9)
                self.assertAlmostEqual(float(shift[1] / shift[0]), want[1] / want[0], places=9)
            else:
                self.assertTrue(np.allclose(shift, want))


class TestRecentreAgain(unittest.TestCase):
    """Dev flag recentre_again (NOTES 48): default off; one further re-centre to the first move's full goal after a
    refused plan that follows an executed re-centre; the clearance floor is not changed."""

    def test_default_off_and_validation(self):
        order = dict(source='S07', destination='D01', part='part2')
        lib = dict(count=0, part_id='part2', candidates=[])
        with tempfile.TemporaryDirectory() as w:
            p = S.ShelfRegrasp(ROOT, order, lib, None, w, [], regrasp_recentre='refused')
            self.assertFalse(p.recentre_again)
            self.assertIsNone(p.recentre_base)
            self.assertNotIn('regrasp_recentre_again', p.info)
            with self.assertRaises(ValueError):
                S.ShelfRegrasp(ROOT, order, lib, None, w, [], recentre_again=True)
            with self.assertRaises(ValueError):
                S.ShelfRegrasp(ROOT, order, lib, None, w, [], regrasp_recentre='refused', recentre_again='yes')
            on = S.ShelfRegrasp(ROOT, order, lib, None, w, [], regrasp_recentre='refused', recentre_again=True)
            self.assertTrue(on.info['regrasp_recentre_again'])
        self.assertEqual(S.RECENTRE_AGAIN, 1.)
        self.assertEqual(S.PART_CLEAR_M, .01)

    def test_trigger_needs_an_executed_move_and_a_refusal_once(self):
        from types import SimpleNamespace
        due = S.ShelfRegrasp._recentre_again_due
        base = np.array([0.1, 0.2])
        fake = SimpleNamespace(recentre_again=True, recentre_base=base, recentre_again_used=False, diag=None, steps=2)
        self.assertTrue(due(fake, [{'reason': 'part clearance 10.0 mm: x'}]))
        self.assertFalse(due(fake, []))                                   # no refusal
        for k, v in (('recentre_base', None), ('recentre_again_used', True), ('diag', 'noexit'),
                     ('steps', S.MAX_STEPS), ('recentre_again', False)):
            self.assertFalse(due(SimpleNamespace(**dict(vars(fake), **{k: v})), [{'reason': 'wrist IK'}]))

    def test_plan_next_flow_and_wiring(self):
        from types import SimpleNamespace
        from unittest import mock
        def run(flag, used, base=np.array([0.1, 0.2])):
            calls = []
            def recentre_again(joints, T, options, kw, default_first=False, again=False):
                calls.append(('again', again))
                return True
            fake = SimpleNamespace(state='observe 3', bank={'candidates': []}, stroke2_lib={'candidates': []}, diag=None,
                                   clearance=object(), info={}, regrasp_recentre='refused', support_recentred=True,
                                   steps=2, recentre_again=flag, recentre_base=base, recentre_again_used=used,
                                   _plan_variants=lambda T, o, q, kw, nxt, default_only=False: (None, [{'id': 'c', 'reason': 'wrist IK'}]),
                                   _step_again=lambda j: False, _support_recentre=recentre_again,
                                   _record=lambda **kw: None, _stop=lambda r: calls.append(('stop', r)),
                                   _begin_end_look=lambda q, T: False, _recentre_due=lambda rej: False,
                                   _recentre_again_due=lambda rej: S.ShelfRegrasp._recentre_again_due(
                                       SimpleNamespace(recentre_again=flag, recentre_base=base, recentre_again_used=used,
                                                       diag=None, steps=2), rej))
            with mock.patch.object(S, 'rank', lambda lib, T, limit: []):
                S.ShelfRegrasp._plan_next_impl(fake, np.eye(4), np.zeros(50), None)
            return calls, fake
        self.assertEqual(run(True, False)[0], [('again', True)])          # one further move after the refusal
        self.assertEqual(run(True, True)[0][0][0], 'stop')                  # already used: no second move
        self.assertEqual(run(False, False)[0][0][0], 'stop')                # flag off: no move
        self.assertEqual(run(True, False, base=None)[0][0][0], 'stop')      # no executed first move: no move

    def test_wiring_is_flag_gated(self):
        eng = str(Path(__file__).with_name('engine.py'))
        src = Path(eng).read_text(encoding='utf-8')
        self.assertIn("regrasp_recentre_again needs regrasp_recentre", src)
        self.assertIn("regrasp_recentre_again needs shelf_regrasp", src)
        self.assertIn("shelf_job['regrasp_recentre_again']=True", src)
        self.assertIn("--regrasp-recentre-again", src)
        pol = Path(__file__).with_name('policy.py').read_text(encoding='utf-8')
        self.assertIn("{'recentre_again':True} if shelf.get('regrasp_recentre_again') else {}", pol)

    def test_goal_is_the_first_move_full_shift(self):
        from types import SimpleNamespace
        from unittest import mock
        recs = []
        q_now = np.zeros(50)
        q_now[:2] = [-0.0285, 0.0039]                  # after 0.75 of a 38 mm shift
        base = np.array([-0.038, 0.0052])              # the first stance plus the full shift
        fake = SimpleNamespace(hold=SimpleNamespace(arm=SimpleNamespace(bank=lambda path: ([path], [path]))),
                               _q=lambda j: q_now.copy(), _record=lambda **k: recs.append(k),
                               _executor=lambda q0, segs: segs, state='observe 3', nom=q_now.copy(),
                               steps=2, recentre_base=base, diag=None)

        def variants(T, options, qa, kw, nxt, default_only=False):
            if np.allclose(qa[:2], base, atol=1e-9):
                return ('pick', 'default', .011), []
            return None, [{'reason': 'part clearance 9.0 mm: x'}]
        fake._plan_variants = variants
        with mock.patch('trimstack.approach_align._plan', lambda arm, a, b: np.stack([a, b])):
            self.assertTrue(S.ShelfRegrasp._support_recentre(fake, np.zeros(43), np.eye(4), [], {}, again=True))
        self.assertEqual(fake.state, 'recentre')
        self.assertTrue(np.allclose(fake.nom[:2], base))
        self.assertEqual((recs[-1]['fraction'], recs[-1]['again']), (1., True))
        self.assertTrue(np.allclose(fake.recentre_base, base))            # the stored goal is not overwritten
        # already at the goal, or less than 2 mm away: no move
        fake.state = 'observe 3'
        fake._q = lambda j: np.concatenate([base, np.zeros(48)])
        with mock.patch('trimstack.approach_align._plan', lambda arm, a, b: np.stack([a, b])):
            self.assertFalse(S.ShelfRegrasp._support_recentre(fake, np.zeros(43), np.eye(4), [], {}, again=True))
            fake._q = lambda j: np.concatenate([base + [0.0015, 0.], np.zeros(48)])
            self.assertFalse(S.ShelfRegrasp._support_recentre(fake, np.zeros(43), np.eye(4), [], {}, again=True))
        self.assertEqual(fake.state, 'observe 3')

    def test_again_cap_and_failure_record(self):
        from types import SimpleNamespace
        from unittest import mock
        recs = []
        q_now = np.zeros(50)
        fake = SimpleNamespace(hold=SimpleNamespace(arm=SimpleNamespace(bank=lambda path: ([path], [path]))),
                               _q=lambda j: q_now.copy(), _record=lambda **k: recs.append(k),
                               _executor=lambda q0, segs: segs, state='observe 3', nom=q_now.copy(), steps=2,
                               recentre_base=np.array([0.06, 0.]), diag=None)
        fake._plan_variants = lambda T, o, qa, kw, nxt, default_only=False: (None, [{'reason': 'wrist IK'}])
        with mock.patch('trimstack.approach_align._plan', lambda arm, a, b: np.stack([a, b])):
            self.assertFalse(S.ShelfRegrasp._support_recentre(fake, np.zeros(43), np.eye(4), [], {}, again=True))
        self.assertEqual(recs[-1]['again'], True)                          # beyond the cap: no move, recorded
        fake.recentre_base = np.array([0.03, 0.])
        with mock.patch('trimstack.approach_align._plan', lambda arm, a, b: np.stack([a, b])):
            self.assertFalse(S.ShelfRegrasp._support_recentre(fake, np.zeros(43), np.eye(4), [], {}, again=True))
        self.assertEqual((recs[-1]['fraction'], recs[-1]['again']), (None, True))   # both again plans refused

    def test_base_set_only_on_an_executed_move(self):
        from types import SimpleNamespace
        from unittest import mock
        q = np.zeros(50)
        shift = np.array([-0.038, 0.0052])
        recs = []
        fake = SimpleNamespace(hold=SimpleNamespace(arm=SimpleNamespace(bank=lambda path: ([path], [path]))),
                               _q=lambda j: q.copy(), _recentre=lambda qq, force=False: shift.copy(),
                               _record=lambda **k: recs.append(k), _executor=lambda q0, segs: segs,
                               state='observe 3', nom=q.copy(), steps=1, recentre_base=None, diag=None)
        fake._plan_variants = lambda T, options, qa, kw, nxt, default_only=False: (None, [{'reason': 'wrist IK'}])
        with mock.patch('trimstack.approach_align._plan', lambda arm, a, b: np.stack([a, b])):
            self.assertFalse(S.ShelfRegrasp._support_recentre(fake, np.zeros(43), np.eye(4), [], {}))
        self.assertIsNone(fake.recentre_base)                              # refused everywhere: no base, no trigger
        def variants(T, options, qa, kw, nxt, default_only=False):
            if np.allclose(qa[:2], shift, atol=1e-9):                     # the 1.0 fraction passes
                return ('pick', 'default', .011), []
            return None, [{'reason': 'wrist IK'}]
        fake._plan_variants = variants
        with mock.patch('trimstack.approach_align._plan', lambda arm, a, b: np.stack([a, b])):
            self.assertTrue(S.ShelfRegrasp._support_recentre(fake, np.zeros(43), np.eye(4), [], {}))
        self.assertTrue(np.allclose(fake.recentre_base, shift))
        self.assertNotIn('again', recs[-1])


class TestRowOneBase(unittest.TestCase):
    """Row-1 slot S01: Pick plans from the dock base unless keep_base (dev flag shelf_regrasp only) is set."""

    def test_keep_base_plans_from_the_stepped_back_start(self):
        from .motion import Pick, dock_qpos
        from .grasp_bench import Bench
        from .grasp_window import settle_pulled
        from .grasps import rank
        from .job import STORE
        self.assertFalse(inspect.signature(Pick).parameters['keep_base'].default)
        lib_path = STORE / 'libraries' / 'part2.json'
        if not lib_path.is_file():
            self.skipTest('part2 library not in TRIM_RUNS')
        lib = json.loads(lib_path.read_text())
        b = Bench(ROOT, 'part2', spec={'source_slot': 'S01', 'setback_m': .006 - .16})
        settle_pulled(b)
        T = b.T.copy()
        T[:3, 3] += np.asarray(b.slot['pos'], float)
        q = dock_qpos(ROOT, 'S01').copy()
        q[0] -= .20                                   # a 0.20 m step back
        opts = rank(lib, T, limit=len(lib['candidates']))
        on = Pick(ROOT, 'S01', T, opts, start=q, insert_pull_m=.30, keep_left_arm=True, keep_base=True)
        self.assertIsNotNone(on.candidate)
        self.assertTrue(np.allclose(on.arm.ctx['start'][:19], q[:19]))
        off = Pick(ROOT, 'S01', T, opts, start=q, insert_pull_m=.30, keep_left_arm=True)
        # Default: the plan is made from the dock base and legs, 0.20 m from the robot; every candidate then fails
        # the wrist IK for this pull (the symptom keep_base removes).
        self.assertIsNone(off.candidate)
        self.assertTrue(off.rejected and all('wrist IK' in r['reason'] for r in off.rejected))

    def test_regrasp_planner_calls_keep_base_and_engine_refuses_row_one(self):
        src = inspect.getsource(S.ShelfRegrasp._plan_clear)
        self.assertEqual(src.count('self._pick('), src.count('keep_base=True'))
        self.assertIn("db.slots[slot]['row']<2", inspect.getsource(engine))


class TestTorsoPitch(unittest.TestCase):
    """keep_torso_pitch (dev flag shelf_regrasp only, default False)."""

    def test_default_off_and_exit_pitch(self):
        from .motion import Pick
        self.assertFalse(inspect.signature(Pick).parameters['keep_torso_pitch'].default)
        q = observe_qpos(ROOT, 'S07').copy()
        q[21] = -.20
        self.assertEqual(Pick(ROOT, 'S07', None, [], start=q).arm.exit_torso[2], 0.)
        self.assertAlmostEqual(Pick(ROOT, 'S07', None, [], start=q, keep_torso_pitch=True).arm.exit_torso[2], -.20)
        src = inspect.getsource(S.ShelfRegrasp._plan_clear)
        self.assertEqual(src.count('self._pick('), src.count('keep_torso_pitch=pitch'))
        self.assertEqual(S.KEEP_STANCE_PITCH, ('stroke 2',))


class TestRetract(unittest.TestCase):
    """Release-2 retract: a raise that brings the open hand toward the part falls back to a back-first retract."""

    def test_back_first_when_the_raise_approaches_the_part(self):
        import mujoco as mj
        from .motion import Pick
        q = observe_qpos(ROOT, 'S07')
        arm = Pick(ROOT, 'S07', None, [], start=q).arm
        arm.d.qpos[:] = q
        mj.mj_kinematics(arm.m, arm.d)
        p0, R = arm.d.xpos[arm.hand].copy(), arm.d.xmat[arm.hand].reshape(3, 3).copy()
        q0 = arm.solve(q.copy(), p0 + [.15, 0., .05], R)
        arm.d.qpos[:] = q0
        mj.mj_kinematics(arm.m, arm.d)
        start = arm.d.xpos[arm.hand].copy()

        def near(qx):      # a part edge above the open hand: raising in place closes the gap, backing away opens it
            arm.d.qpos[:] = qx
            mj.mj_kinematics(arm.m, arm.d)
            w = arm.d.xpos[arm.hand]
            return .003 - max(0., w[2] - start[2]) + 10 * max(0., start[0] - w[0])
        old = S.ShelfRegrasp._retract(arm, q0, start, R)
        self.assertEqual((old[1], old[2], old[3]), (S.RETRACT_M, S.RAISE_M[0], False))
        track, back_m, raise_m, first = S.ShelfRegrasp._retract(arm, q0, start, R, near)
        self.assertTrue(first)
        self.assertGreaterEqual(min(near(x) for x in track), min(S.RETRACT_CLEAR_M, near(q0)) - .0005)
        arm.d.qpos[:] = track[-1]
        mj.mj_kinematics(arm.m, arm.d)
        self.assertAlmostEqual(arm.d.xpos[arm.hand][0], start[0] - back_m, places=3)
        self.assertAlmostEqual(arm.d.xpos[arm.hand][2], start[2] + raise_m, places=3)
        with self.assertRaises(S.Unreachable):
            S.ShelfRegrasp._retract(arm, q0, start, R, lambda qx: -1. if np.any(qx != q0) else 0.)


class TestPulledTieBreak(unittest.TestCase):
    def test_median_of_tied_fits_along_the_long_axis(self):
        from unittest import mock
        import trimstack.vision_pulled as VP
        from scipy.spatial.transform import Rotation
        prior = np.eye(4)
        prior[:3, :3] = Rotation.from_euler('z', 20, degrees=True).as_matrix()   # long axis off world x
        prior[:3, 3] = [.2, .95, 1.14]
        calls = []

        def fake_icp(Q, A0, V, N, tree, iters=30):
            k = len(calls)
            calls.append(k)
            A = prior.copy()
            # Tied fits at +30, -2, -1, +0, +1 mm along the long axis; every other start scores clearly worse
            shift = {0: .030, 1: -.002, 2: -.001, 3: 0., 4: .001}.get(k, -.050)
            A[:3, 3] += shift * prior[:3, 0]
            dist = np.full(len(Q), .0006 if k < 5 else .0015)
            return A, dist
        P = np.random.default_rng(0).normal(size=(400, 3)) * .01 + prior[:3, 3]
        spec = dict(frame_s=1., now_s=1.)
        with mock.patch.object(VP, '_inputs', lambda sp: ({}, None, 'cad', np.eye(4))), \
                mock.patch.object(VP, '_cad', lambda path: (np.zeros((3, 3)), np.zeros((3, 3)), None)), \
                mock.patch.object(VP, '_points', lambda *a: P), mock.patch.object(VP, '_icp', fake_icp):
            res = VP.estimate_pulled(None, np.zeros((4, 4)), spec, prior)
        self.assertEqual(len(calls), len(VP.STARTS_X) * len(VP.STARTS_PITCH_DEG) * len(VP.STARTS_Z))
        self.assertTrue(res['ok'])
        got = np.asarray(res['T_rack_part'])[:3, 3]
        np.testing.assert_allclose(got, prior[:3, 3], atol=1e-9)     # median of the five tied fits along prior x

    def test_constants(self):
        import trimstack.vision_pulled as VP
        self.assertEqual(VP.STARTS_Z, (0., -.01, -.02))
        self.assertTrue(all(z <= 0 for z in VP.STARTS_Z))      # a released part never rises above the prior
        self.assertGreater(VP.SIDE_CROP_M, .003)
        self.assertLess(VP.TIE_SCORE_M, 1e-4)


class TestStepAgain(unittest.TestCase):
    """A refused stroke-2 plan from the measured stance starts one more step back (within MAX_STEPS)."""

    def test_conditions(self):
        from types import SimpleNamespace
        from .locomotion import FORWARD_LEAD
        calls = []
        for steps, rng, want in ((1, .45, True), (S.MAX_STEPS, .45, False), (1, .53, False)):
            fake = SimpleNamespace(target_range=.547, nom=np.r_[-rng, np.zeros(49)], steps=steps, state='observe 2',
                                   _record=lambda **k: None,
                                   _begin_loco=lambda j, again=None: calls.append(again))
            self.assertEqual(S.ShelfRegrasp._step_again(fake, np.zeros(43)), want)
            self.assertEqual(fake.state, 'step back' if want else 'observe 2')
            self.assertEqual(fake.steps, steps)
        self.assertEqual(len(calls), 1)
        self.assertAlmostEqual(calls[0], .547 - .45 + FORWARD_LEAD)


class TestReanchor(unittest.TestCase):
    def test_anchor_moves_with_the_correction(self):
        from types import SimpleNamespace
        sk = SimpleNamespace(p=np.array([-.45, 1.20]), anchor=np.array([-.40, 1.10]))
        S.ShelfRegrasp._reanchor(sk, 0, -.47)
        S.ShelfRegrasp._reanchor(sk, 1, 1.17)
        np.testing.assert_allclose(sk.p, [-.47, 1.17])
        np.testing.assert_allclose(sk.anchor, [-.42, 1.07])   # p = anchor - foot stays consistent
        sk = SimpleNamespace(p=np.array([0., 0.]), anchor=None)
        S.ShelfRegrasp._reanchor(sk, 0, .1)
        np.testing.assert_allclose(sk.p, [.1, 0.])


class TestShelfSummary(unittest.TestCase):
    """Evaluator-only stage table: estimate error is computed against the capture snapshot with the same frame time."""

    def snap(self, k, tag, x, **kw):
        return dict(k=k, t=k / 1000, tag=tag, base_xyz=[x, 1.18, .78], base_yaw_deg=0., part_xyz=[.2, .95, 1.14],
                    part_R=np.eye(3).tolist(), part_tilt_deg=2., part_rear_m=.6, part_on_rack=True,
                    robot_on_part=False, **kw)

    def test_errors_and_step_back(self):
        T = np.eye(4)
        T[:3, 3] = [.203, .95, 1.14]
        truth = [self.snap(100, 'phase', -.35, phase='release 1 | stow arm'),
                 self.snap(200, 'phase', -.35, phase='release 1 | hold'),
                 self.snap(300, 'phase', -.35, phase='step back | SONIC idle'),
                 self.snap(400, 'phase', -.56, phase='stance transition'),
                 self.snap(500, 'capture', -.56, frame_s=.5)]
        log = [dict(event='stance estimate', base_xy=[-.55, 1.18], base_z=.78),
               dict(event='pulled estimate', ok=True, reason='registered', frame_s=.5, T_world_part=T.tolist(),
                    median_mm=.5, points=900)]
        with tempfile.TemporaryDirectory() as d:
            out = engine.shelf_summary(Path(d), truth, dict(shelf=log))
            saved = json.loads((Path(d) / 'shelf_stages.json').read_text())
        self.assertEqual(len(saved['truth']), 5)
        self.assertAlmostEqual(out['estimates'][0]['err_mm'], 3.0, places=2)
        self.assertAlmostEqual(out['estimates'][0]['err_deg'], 0., places=3)
        self.assertAlmostEqual(out['step_back']['realised_back_m'], .21, places=4)
        self.assertAlmostEqual(out['step_back']['base_est_err_x_m'], .01, places=4)
        self.assertTrue(out['release_1']['on_rack'])
        self.assertEqual(out['step_back']['moves'], 0)
        self.assertNotIn('forward_m', out['step_back'])   # policy odometry never overwrites truth keys


class TestPulledEstimatorGates(unittest.TestCase):
    def spec(self, now, frame):
        return dict(now_s=now, frame_s=frame)

    def test_refuses_stale_frame_and_missing_depth(self):
        prior = np.eye(4)
        self.assertEqual(estimate_pulled(None, np.zeros((4, 4)), self.spec(1., .7), prior)['reason'], 'stale frame')
        r = estimate_pulled(None, None, self.spec(1., .95), prior)
        self.assertFalse(r['ok'])
        self.assertEqual(r['reason'], 'depth required')
        self.assertIsNone(r['T_camera_part'])

    def test_crop_ignores_prior_vertices_beside_the_head(self):
        from .vision_pulled import _points, MIN_FRONT_FRACTION
        K = np.array([[500., 0., 50.], [0., 500., 50.], [0., 0., 1.]])
        T = np.eye(4)                                   # camera frame = world frame (z forward)
        V = np.c_[np.zeros(400), np.zeros(400), np.linspace(-.1, .9, 400)]   # samples along the view axis
        s = dict(pos=[0., 0., 0.], size=[1., 10., 10.])
        depth = np.full((101, 101), .5)
        # 2 of the 10 sampled vertices are closer than 0.05 m: the crop uses the rest (the old rule returned no points).
        self.assertGreater((V[::40][:, 2] >= .05).mean(), MIN_FRONT_FRACTION)
        self.assertGreater(len(_points(depth, s, T, K, np.eye(4), V)), 0)
        far = V.copy()
        far[:, 2] -= .6                                  # most of the part beside or behind the camera: refused
        self.assertEqual(len(_points(depth, s, T, K, np.eye(4), far)), 0)



class TestFrontEndLook(unittest.TestCase):
    """Front-end look (dev flag shelf_regrasp only, NOTES 26): the near-end fit and the look sequence."""

    @staticmethod
    def scene(shape=(270, 480), truth=np.eye(4)):
        from .vision import _cad, intrinsics, _design
        slots, parts = _design(str(Path(ROOT).resolve()))
        V, _, _ = _cad(str(Path(ROOT) / parts[slots['S07']['part']]['visual']))
        K = intrinsics(shape)
        x_lo = V[:, 0].min()
        eye, at = np.array([x_lo - .25, .12, .25]), np.array([x_lo + .05, 0., 0.])
        z = (at - eye) / np.linalg.norm(at - eye)
        x = np.cross(z, [0, 0, 1.])
        x /= np.linalg.norm(x)
        Tc = np.eye(4)
        Tc[:3, :3] = np.stack([x, np.cross(z, x), z])
        Tc[:3, 3] = -Tc[:3, :3] @ eye
        C = (V @ truth[:3, :3].T + truth[:3, 3]) @ Tc[:3, :3].T + Tc[:3, 3]   # the part at truth, splatted 3x3 over a wall
        q = C @ K.T
        uv = np.round(q[:, :2] / q[:, 2:3]).astype(int)
        depth = np.full(shape, 1.5, np.float32)
        for du in (-1, 0, 1):
            for dv in (-1, 0, 1):
                u, v = uv[:, 0] + du, uv[:, 1] + dv
                ok = (u >= 0) & (u < shape[1]) & (v >= 0) & (v < shape[0]) & (C[:, 2] > .05)
                np.minimum.at(depth, (v[ok], u[ok]), C[ok, 2].astype(np.float32))
        return depth, dict(root=ROOT, slot='S07', T_camera_rack=Tc, frame_s=0., now_s=0.)

    def test_fit_recovers_a_long_axis_offset(self):
        from .vision_pulled import fit_front_end, end_in_view
        depth, spec = self.scene()
        self.assertGreater(end_in_view(spec, np.eye(4), depth.shape), S.END_LOOK_VIEW)
        for off in (0., .007, -.012):
            T = np.eye(4)
            T[0, 3] = off
            r = fit_front_end(depth, spec, T)
            self.assertTrue(r['ok'], r['reason'])
            self.assertAlmostEqual(r['delta_m'], -off, delta=.0011)
            self.assertEqual(r['near_end'], '-x')

    def test_fit_refuses_without_the_part_in_view(self):
        from .vision_pulled import fit_front_end, end_in_view
        depth, spec = self.scene()
        r = fit_front_end(np.full(depth.shape, 1.5, np.float32), spec, np.eye(4))
        self.assertFalse(r['ok'])
        self.assertIsNone(r['delta_m'])
        T = np.eye(4)
        T[0, 3] = 3.                                  # far beside the camera
        self.assertEqual(end_in_view(spec, T, depth.shape), 0)
        self.assertFalse(fit_front_end(depth, spec, T)['ok'])

    def test_look_off_once_and_not_in_diagnosis(self):
        from types import SimpleNamespace
        from unittest import mock
        recs = []
        for kw in (dict(end_looks=1, diag=None), dict(end_looks=0, diag='slow')):
            fake = SimpleNamespace(_record=lambda **k: recs.append(k), **kw)
            self.assertFalse(S.ShelfRegrasp._begin_end_look(fake, np.zeros(50), np.eye(4)))
        with mock.patch.object(S, 'END_LOOK', False):
            fake = SimpleNamespace(_record=lambda **k: recs.append(k), end_looks=0, diag=None)
            self.assertFalse(S.ShelfRegrasp._begin_end_look(fake, np.zeros(50), np.eye(4)))
        self.assertEqual(recs, [])
        self.assertFalse(S.END_LOOK)                      # off (NOTES 28); code kept
        self.assertEqual(S.END_LOOK_YAWS, (-1.0, -1.3))

    def test_return_plans_at_the_corrected_estimate_or_asks_for_an_image(self):
        from types import SimpleNamespace
        from scipy.spatial.transform import Rotation
        T1 = np.eye(4)
        T1[0, 3] = -.01
        for deg, image in ((.2, False), (1., True)):
            planned, recs = [], []
            r = Rotation.from_euler('z', deg, degrees=True).as_quat()      # x y z w
            fake = SimpleNamespace(endlook=dict(imu=np.array([1., 0, 0, 0]), T1=T1, fit_ok=True, q=np.zeros(50)),
                                   imu=np.r_[r[3], r[:3]],
                                   _record=lambda **k: recs.append(k), _q=lambda j: np.zeros(50),
                                   _plan_next=lambda T, q, j: planned.append(T), state='end return')
            self.assertEqual(S.ShelfRegrasp._end_return(fake, SimpleNamespace(joints=np.zeros(43))), image)
            self.assertEqual(fake.state, 'observe 3')
            self.assertAlmostEqual(recs[0]['pelvis_turn_deg'], deg, places=3)
            self.assertEqual(len(planned), 0 if image else 1)
            if planned:
                self.assertIs(planned[0], T1)
        # Fit refused and the posture back: the pre-look plan is kept, not planned again.
        planned, recs = [], []
        old = SimpleNamespace(candidate={'id': 'c'})
        fake = SimpleNamespace(endlook=dict(imu=np.array([1., 0, 0, 0]), T1=T1, fit_ok=False, q=np.zeros(50), pick=old,
                                            plan=dict(candidate='c', plan_variant='default', plan_clearance_m=None)),
                               imu=np.array([1., 0, 0, 0]), info={}, _record=lambda **k: recs.append(k),
                               _q=lambda j: np.zeros(50), _plan_next=lambda T, q, j: planned.append(T), state='end return')
        self.assertFalse(S.ShelfRegrasp._end_return(fake, SimpleNamespace(joints=np.full(43, .01))))
        self.assertEqual((fake.state, fake.pick, planned), ('regrasp', old, []))
        self.assertEqual(fake.info, dict(candidate='c', plan_variant='default'))
        fake.state = 'end return'
        S.ShelfRegrasp._end_return(fake, SimpleNamespace(joints=np.full(43, .05)))   # posture not back: plan again
        self.assertEqual(len(planned), 1)

    def test_fit_on_the_plus_x_end(self):
        from .vision_pulled import fit_front_end
        flip = np.diag([-1., -1., 1., 1.])            # the part turned 180 deg about z: its +x end faces the camera
        depth, spec = self.scene(truth=flip)
        for off in (0., .009):
            T = flip.copy()
            T[0, 3] = -off                            # +off along the flipped part's own x axis
            r = fit_front_end(depth, spec, T)
            self.assertTrue(r['ok'], r['reason'])
            self.assertEqual(r['near_end'], '+x')
            self.assertAlmostEqual(r['delta_m'], -off, delta=.0011)


if __name__ == '__main__':
    unittest.main()
