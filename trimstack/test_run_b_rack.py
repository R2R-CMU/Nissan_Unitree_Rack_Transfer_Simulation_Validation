"""Check "planner against picture" (run_b_rack): rules, part of the driver (setting log), setting, and the real calculation on the pictures of run r2. No simulation step."""
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from . import run_b_flow as RBF
from . import run_b_live as RL
from . import run_b_rack as RK
from . import test_run_b_live as TL

RECORD, SETTINGS = os.environ.get('TRIM_RUN_B_RECORD'), os.environ.get('TRIM_RUN_B_RECORD_ENV')
FAR = {'part_z-': 20., 'part_y-': 21., 'part_y+': 22., 'hand': 60.}


class Rules(unittest.TestCase):
    def test_smaller_distance_by_name(self):
        """Rule 1: per key the smaller value, the hand included. Another order of the keys changes nothing."""
        seen = dict(reversed(list({'part_z-': 19., 'part_y-': 23., 'part_y+': 21.5, 'hand': 58.}.items())))
        for leg in (1, 2): self.assertEqual(RK.rule(leg, FAR, seen), (0, '', {'part_z-': 19., 'part_y-': 21., 'part_y+': 21.5, 'hand': 58.}))
        self.assertEqual(RK.rule(1, FAR, {k: v + 9. for k, v in FAR.items()})[2], FAR)      # a picture that shows more room never loosens the rule

    def test_limit_of_each_leg_and_side(self):
        for height, leg, limit in (('fixed', 1, 3.5), ('fixed', 2, 2.5), ('legs', 1, 3.0), ('legs', 2, 2.0)):
            for side in RBF.SIDES:
                self.assertEqual(RK.rule(leg, FAR, dict(FAR, **{side: FAR[side] - limit}), height=height)[0], 0); n, text, less = RK.rule(leg, FAR, dict(FAR, **{side: FAR[side] - limit - .01}), height=height)
                self.assertEqual((n, less), (2, None)); self.assertIn('planner and picture disagree: %s, planner %.2f mm, picture %.2f mm' % (side, FAR[side], FAR[side] - limit - .01), text)
        self.assertEqual(RK.rule(2, FAR, dict(FAR, hand=1.))[0], 0)                      # rule 2 is for the part; the hand goes into rule 1
        self.assertNotIn('planner and picture disagree', RBF.NEW_PICTURE_RULES)

    def test_no_measurement_comes_first(self):
        far_off = dict(FAR, **{'part_z-': 1.})
        for seen, margins, reason in ((far_off, FAR, 'second solution'), (dict(far_off, **{'part_y+': float('nan')}), FAR, ''), (dict(far_off, hand=float('inf')), FAR, ''), ({k: v for k, v in far_off.items() if k != 'part_y-'}, FAR, ''), ({}, FAR, ''), (None, FAR, ''),
                                      (dict(far_off, **{'part_y-': 'x'}), FAR, ''), (far_off, dict(FAR, **{'part_z-': None}), ''), (far_off, dict(FAR, hand=float('nan')), '')):
            n, text, less = RK.rule(1, margins, seen, reason); self.assertEqual((n, less), (3, None), (seen, margins)); self.assertIn(reason or 'missing or not finite', text)


REFUSE = 'refuse:2.0,1.8;2.9,2.0,2.9;4.5,1.7'                  # numbers of the test; those of a run come with its registration


class Decide(unittest.TestCase):
    """Setting refuse: every limit alone, just inside and just outside, in both directions."""
    L = RL.rack_limits(REFUSE); ZERO = dict.fromkeys(RK.AXES, 0.)

    def of(self, leg=1, front=None, reason='', **less):
        return RK.decide(leg, FAR, {k: v - less.get(k.replace('+', '_plus').replace('-', '_minus'), 0.) for k, v in FAR.items()}, dict(self.ZERO, **(front or {})), self.L, reason)

    def test_each_limit(self):
        for leg, key, most in ((1, 'part_y_plus', 2.), (1, 'part_y_minus', 2.), (2, 'part_y_plus', 1.8), (2, 'part_y_minus', 1.8), (1, 'part_z_minus', 2.9), (2, 'part_z_minus', 2.)):
            name = key.replace('_plus', '+').replace('_minus', '-')
            for v, want in ((most - .01, 0), (most + .01, 2), (-2.89, 0), (-9., 2 if name == 'part_z-' else 0)): n, text, less = self.of(leg, **{key: v}); self.assertEqual(n, want, (leg, key, v)); self.assertEqual(name in text, want == 2)
        for leg in (1, 2):
            n, text, _ = self.of(leg, part_z_minus=-2.91); self.assertEqual(n, 2); self.assertIn('2.9 mm less', text)
            for v, want in ((1.69, 0), (1.71, 2 if leg == 2 else 0), (-9., 0)): n, text, _ = self.of(leg, hand=v); self.assertEqual((n, 'hand planner' in text), (want, want == 2), (leg, v))      # before leg 1 the hand is stored only
            for axis, most in (('depth', 4.5),):
                for sign in (1, -1):
                    self.assertEqual(self.of(leg, front={axis: sign * (most - .01)})[0], 0); n, text, less = self.of(leg, front={axis: sign * (most + .01)}); self.assertEqual((n, less), (2, None)); self.assertIn('%s of the front end' % axis, text)
        self.assertEqual(self.of(front=dict(side=50., height=50.))[0], 0)           # stored only: side and height are judged by the distances over all rows
        n, text, _ = self.of(2, front=dict(depth=5.), part_y_plus=3., hand=4.4); self.assertEqual(n, 2); self.assertTrue(all(x in text for x in ('part_y+', 'hand', 'depth')))      # all broken limits are named

    def test_no_measurement(self):
        self.assertEqual(self.of(reason='slot itself not seen')[:2], (3, 'no measurement of the slot: slot itself not seen')); self.assertEqual(RK.decide(1, FAR, {}, self.ZERO, self.L)[0], 3)
        for bad in (None, {}, dict(self.ZERO, height=float('nan')), dict(self.ZERO, depth=float('inf')), dict(depth=0., height=0.)): self.assertEqual(RK.decide(1, FAR, FAR, bad, self.L)[0], 3, bad)
        self.assertEqual(RK.decide(1, FAR, dict(FAR, hand=float('nan')), self.ZERO, self.L)[0], 3)

    def test_the_smaller_distance_goes_on(self):
        n, _, less = self.of(part_y_plus=1.5, part_z_minus=-1., hand=.7); self.assertEqual(n, 0); self.assertEqual(less, dict(FAR, **{'part_y+': FAR['part_y+'] - 1.5, 'hand': FAR['hand'] - .7}))

    def test_front_end(self):
        """Box of 400 x 40 x 20 mm, pushed and turned: the difference is that of the front end, planner minus picture, in rack axes."""
        from scipy.spatial.transform import Rotation as R
        P = np.array([[x, y, z] for x in (0., .1, .385, .4) for y in (-.02, .02) for z in (-.01, .01)]); Pb = np.eye(4); Pb[:3, 3] = [.2, -.25, 1.1]
        Pp = Pb.copy(); Pp[:3, 3] -= [.001, -.002, .003]; d, turn = RK.front_difference(P, Pb, Pp); np.testing.assert_allclose([d[k] for k in RK.AXES], [1., -2., 3.], atol=1e-9); np.testing.assert_allclose(turn, 0., atol=1e-9)
        Pp = Pb.copy(); Pp[:3, :3] = R.from_euler('y', -.5, degrees=True).as_matrix(); d, turn = RK.front_difference(P, Pb, Pp); self.assertAlmostEqual(d['height'], -1e3 * .3925 * np.sin(np.radians(.5)), delta=.05); np.testing.assert_allclose(turn, [0., .5, 0.], atol=1e-9)      # nose up in the picture: the planner is lower at the front


class Moved(unittest.TestCase):
    def test_row_0_has_the_part_where_the_picture_shows_it(self):
        from scipy.spatial.transform import Rotation as R
        def T(v): x = np.eye(4); x[:3, :3] = R.from_rotvec(v[3:]).as_matrix(); x[:3, 3] = v[:3]; return x
        rng = np.random.default_rng(3); base, hand_part, Pp = (T(rng.normal(size=6) * .5) for _ in range(3)); Pb = base @ hand_part; q = R.from_matrix(base[:3, :3]).as_quat()
        new = RK.moved_body(dict(pelvis_pos=base[:3, 3], pelvis_quat=q[[3, 0, 1, 2]], q=7), Pb, Pp, base); B = np.eye(4); B[:3, :3] = R.from_quat(np.r_[new['pelvis_quat'][1:], new['pelvis_quat'][0]]).as_matrix(); B[:3, 3] = new['pelvis_pos']
        self.assertLess(np.abs(B @ hand_part - Pp).max(), 1e-12); self.assertEqual(new['q'], 7)


class Driver(TL.Case):
    """Setting log in the driver with stub parts: whatever the check does, the commands are those of "off"."""
    def run_with(self, check, **kw):
        with self.short():
            r = TL.Rig(**kw)
            if check is not None: r.live.p['rack_check'] = check
            r.run()
        return r

    def same(self, a, b):
        self.assertEqual(len(a.out), len(b.out)); self.assertEqual(a.states, b.states); self.assertEqual([e[1:] for e in a.live.events], [e[1:] for e in b.live.events])
        for x, y in zip(a.out, b.out):
            self.assertEqual((x[0], x[3], x[5]), (y[0], y[3], y[5]))
            for u, v in ((x[1], y[1]), (x[2], y[2]), (x[4], y[4])): self.assertTrue((u is None and v is None) or np.array_equal(u, v), x[0])

    def test_limits_of_the_fixed_height_never_decide(self):
        """The same distances, 2.2 mm too optimistic, judged with the limits of both heights: another number and text in the log, the same commands, states and events as without the check."""
        less = {k: v - 2.2 for k, v in FAR.items()}; off = self.run_with(None); got = {}
        for height in ('fixed', 'legs'):
            r = self.run_with(lambda leg, picture, W, result: dict(zip(('rule', 'text', 'reduced_mm'), RK.rule(leg, FAR, less, height=height)), height=height)); self.same(off, r); got[height] = r.live.summary()['rack_check']['records']; self.assertEqual(r.live.summary()['end_kind'], off.live.summary()['end_kind'])
        self.assertEqual([x['rule'] for x in got['fixed']], [0, 0]); self.assertEqual([x['rule'] for x in got['legs']], [0, 2]); self.assertIn('(limit 2.0 mm)', got['legs'][1]['text']); self.assertEqual([x['height'] for x in got['fixed'] + got['legs']], ['fixed'] * 2 + ['legs'] * 2)

    def test_log_sends_the_commands_of_off(self):
        """Accepted, disagreement, no measurement, an exception, a late result (planted: longer than the slot) and an answer that is no dict."""
        off = self.run_with(None); self.assertEqual(off.states, TL.DOWN); self.assertEqual(off.live.summary()['rack_check'], dict(setting='off', records=[])); calls = []

        def slow(*a): RL.time.sleep(.12); return dict(rule=0, text='')
        def crash(*a): raise ValueError('planted')
        def good(leg, picture, W, result): calls.append((leg, picture, W, result)); return dict(rule=0, text='')
        for name, check, want in (('good', good, (0, '', False)), ('disagree', lambda *a: dict(rule=2, text='planner and picture disagree: x'), (2, 'disagree', False)), ('nothing', lambda *a: dict(rule=3, text='no measurement of the rack: x'), (3, 'no measurement', False)),
                                  ('crash', crash, (3, 'no measurement of the rack: ValueError: planted', False)), ('late', slow, (0, '', True)), ('no dict', lambda *a: 7, (3, 'TypeError', False))):
            with self.subTest(name):
                r = self.run_with(check); self.same(off, r); s = r.live.summary(); self.assertEqual((s['rack_check']['setting'], s['errors'], len(s['jobs'])), ('log', off.live.summary()['errors'], len(off.live.jobs)))
                self.assertEqual([x['leg'] for x in s['rack_check']['records']], [1, 2])
                for x in s['rack_check']['records']: self.assertEqual((x['rule'], x['late']), (want[0], want[2]), x); self.assertIn(want[1], x['text']); self.assertGreaterEqual(x['sum_s'], x['wall_s'])
        self.assertEqual([c[0] for c in calls], [1, 2])
        for (leg, picture, W, result), e in zip(calls, off.live.estimates): self.assertEqual(picture['t'], e['t_picture']); self.assertTrue(np.array_equal(W, np.array(e['W']))); self.assertEqual(set(picture), {'t', 'depth', 'joints'}); self.assertIn('path', result)

    def test_computing_and_waiting_time(self):
        """Work and sleep are told apart; the numbers stand in every record; a kernel without them changes nothing in the run."""
        def work():
            e = RL.time.process_time() + .1
            while RL.time.process_time() < e: pass
        for fn, low, high in ((work, .1, .15), (lambda: RL.time.sleep(.1), 0., .05)):
            j = RL.SlotJob('x', 0., 1., fn); self.assertTrue(low <= j.rec['cpu_all_s'] < high, j.rec); self.assertGreaterEqual(j.rec['cpu_wait_s'], 0.); self.assertLess(j.rec['cpu_wait_s'], 1.)
        check = lambda *a: dict(rule=0, text=''); r = self.run_with(check); s = r.live.summary()
        for x in s['jobs'] + s['rack_check']['records']: self.assertGreaterEqual(x['cpu_all_s'], 0., x); self.assertGreaterEqual(x['cpu_wait_s'], 0., x)
        with mock.patch.object(RL.os, 'listdir', side_effect=OSError('planted')):
            q = self.run_with(check)
        self.same(r, q); s = q.live.summary(); self.assertEqual({x['cpu_wait_s'] for x in s['jobs'] + s['rack_check']['records']}, {None}); self.assertEqual({x['outcome'] for x in s['jobs']}, {'ok'})
        for absurd in (dict(cpu_all_s=1e12, cpu_wait_s=1e12), dict(cpu_all_s=-1e12, cpu_wait_s=float('nan')), dict(cpu_all_s=None, cpu_wait_s='x')):      # nothing in the run decides with these numbers
            with mock.patch.object(RL, 'work_times', lambda *a, v=absurd: v): q = self.run_with(check)
            self.same(r, q); self.assertEqual(len([x for x in q.live.summary()['jobs'] if x['cpu_all_s'] == absurd['cpu_all_s']]), len(q.live.jobs)); self.assertEqual([x['late'] for x in q.live.summary()['jobs']], [x['late'] for x in r.live.summary()['jobs']])

    def test_refused_correction_and_new_picture(self):
        """The correction refuses first: then there is no check, and the record of the second picture is that of the second picture."""
        n = []

        def first_refused(*a, **k):
            n.append(1)
            if len(n) == 1: raise RBF.PathRefusal('grasp_contact', 'planted')
            return plain(*a, **k)
        with self.short():
            r = TL.Rig(); seen = []; r.live.p['rack_check'] = lambda leg, picture, W, result: seen.append((leg, picture['t'], W[0, 3])) or dict(rule=0, text='')
            plain = r.live.p['correct']; r.live.p['correct'] = first_refused; r.run()
        self.assertEqual(r.live.conn.state, 'done', r.c.reason); recs = r.live.rack_checks; self.assertEqual([(x['leg'], x['rule']) for x in recs], [(1, None), (1, 0), (2, 0)]); self.assertIn('the correction has refused', recs[0]['text'])
        self.assertEqual([s[:2] for s in seen], [(x['leg'], x['t_picture']) for x in recs[1:]]); self.assertGreater(recs[1]['t_picture'], recs[0]['t_picture']); self.assertEqual([s[2] for s in seen], [np.array(e['W'])[0, 3] for e in r.live.estimates[1:]])


class BendOfTheShelf(TL.Case):
    """Only a word in record and log: nothing decides by it, and nothing that it meets ends a run."""
    def test_words(self):
        shelf = lambda **k: dict(ok=True, reason='accepted', local=dict(shelf=k))
        for answer, words in ((shelf(bend=-.123), 'measured, -0.12 mm (limit 0.6)'), (shelf(bend=0.), 'measured, +0.00 mm (limit 0.6)'), (shelf(n_board=299, why='too few points'), 'not measured (too few points beside the slot: 299, 300 needed)'), (shelf(n_board=300), 'not measured (slope of the board not certain)'), (shelf(why='camera behind the face'), 'not measured (camera behind the face)'),
                              (dict(ok=False, reason='rack not visible'), 'not measured (no reading of the shelf: rack not visible)'), (7, 'not measured (answer not readable: AttributeError)'), (shelf(bend='x'), 'not measured (answer not readable: ValueError)')):
            with self.subTest(words): b = RK.bend_of(answer); json.dumps(b); self.assertEqual(RL.bend_text(dict(ok=True, bend=b)), 'bend of the shelf: ' + words)
        for fit, words in ((None, 'no rack fit in the record'), (dict(ok=True), 'NOT RECORDED (the log is older than this entry)'), (7, 'record not readable (AttributeError)'), (dict(bend={}), 'record not readable (KeyError)'), (dict(bend=dict(measured=True)), 'record not readable (KeyError)')):
            self.assertEqual(RL.bend_text(fit), 'bend of the shelf: ' + words)

    def test_the_log_names_it_for_every_fit(self):
        """Both settings of the check, bend measured before leg 1 and not before leg 2; an entry that cannot be read does not end the run."""
        for setting in ('log', REFUSE):
            for second, words in ((dict(bend=dict(measured=False, why='planted')), 'not measured (planted)'), (7, 'record not readable (AttributeError)')):
                with self.subTest(setting=setting, words=words), self.short():
                    r = TL.Rig(); told = []; r.live.log = lambda *a: told.append(' '.join(map(str, a))); refuses = setting != 'log'
                    r.live.p.update(rack_check=lambda leg, *a: dict(rule=0, text='', reduced_mm={k: 55. for k in RBF.MARGIN_KEYS}, fit=dict(bend=dict(measured=True, mm=.2, limit_mm=.6)) if leg == 1 else second), rack_setting=setting); r.live.rack_refuses = refuses; r.run()
                    self.assertEqual(r.states, TL.DOWN, r.c.reason); told = [x for x in told if 'rack check of leg' in x]; self.assertEqual(len(told), 2, told); self.assertIn('bend of the shelf: measured, +0.20 mm (limit 0.6)', told[0]); self.assertIn('bend of the shelf: ' + words, told[1])


class Refusing(TL.Case):
    """Setting refuse in the driver with stub parts."""
    OK = dict(rule=0, text='', reduced_mm={k: 55. for k in RBF.MARGIN_KEYS})

    def run_with(self, check, short=None, **kw):
        with self.short(**(short or {})):
            r = TL.Rig(**kw); r.live.p.update(rack_check=check, rack_setting=REFUSE); r.live.rack_refuses = True; r.run()
        return r

    def test_setting_reaches_the_driver(self):
        with self.short(): r = TL.Rig()
        self.assertFalse(r.live.rack_refuses); parts = dict(r.live.p, rack_setting=REFUSE); live = RL.RunBLive(parts, flag=True, slots=dict(W_ESTIMATE_TICKS=100, CORRECT_TICKS=100, CORRECT_LEG2_TICKS=100), late='refuse', log=lambda *a: None, **TL.WAITS); self.assertTrue(live.rack_refuses)

    def test_accepted_and_the_smaller_distances_go_to_the_drift_rule(self):
        got = []; r = self.run_with(lambda leg, picture, W, result: got.append((leg, picture['t'])) or dict(self.OK)); self.assertEqual(r.states, TL.DOWN, r.c.reason); self.assertEqual([x[0] for x in got], [1, 2]); self.assertEqual([x[1] for x in got], [e['t_picture'] for e in r.live.estimates])
        res = r.live.conn.flow.correct_result; self.assertEqual(res['margins_mm'], self.OK['reduced_mm']); self.assertEqual(res['margins_planner_mm'], dict(TL.StubPlanner.margins)); s = r.live.summary()['rack_check']; self.assertEqual(s['setting'], REFUSE)
        for x in s['records']: self.assertGreaterEqual(x['sum_s'], x['wall_s'])
        with self.short(): off = TL.Rig().run()
        self.assertEqual(len(off.out), len(r.out))                                                                          # the same run, tick by tick
        for x, y in zip(off.out, r.out):
            for u, v in ((x[1], y[1]), (x[2], y[2]), (x[4], y[4])): self.assertTrue((u is None and v is None) or np.array_equal(u, v), x[0])
        little = dict(self.OK, reduced_mm=dict(self.OK['reduced_mm'], **{'part_y+': 1.})); r = self.run_with(lambda *a: dict(little)); self.assertIn('free distance', r.c.reason); self.assertIn('part_y+', r.c.reason); self.assertEqual(r.live.played[-1]['seg'], 'stage1'); self.assertEqual(len(r.live.estimates), 2)      # refused by the drift rule: its one new picture, then the end

    def test_longest_wait_at_the_stop(self):
        with self.short(): r = TL.Rig()
        f = r.live._checked; rec = dict(self.OK, t=1., leg=1, sum_s=.1, wall_s=.1, reduced_mm={'part_y+': 57., 'part_y-': 70., 'part_z-': 60., 'hand': 1.}); out = f((dict(path=1, margins_mm=dict(TL.StubPlanner.margins), picture_max_s=9.), rec))
        self.assertAlmostEqual(out['picture_max_s'], 9. - 3. / r.live.conn.flow.drift['b_mm_s']); self.assertNotIn('picture_max_s', f((dict(path=1, margins_mm=dict(TL.StubPlanner.margins)), rec)))

    def test_refused_is_final(self):
        """No measurement, or disagreement: before leg 1 the arm goes on standing at the waiting point, before leg 2 at the stop. No second picture."""
        for leg, state, seg in ((1, 'correct', 'stage1'), (2, 'correct_stop', 'leg1')):
            for rule, text in ((3, 'no measurement of the slot: slot itself not seen'), (2, 'planner and picture disagree: depth of the front end +4.60 mm (limit 4.5 mm)')):
                with self.subTest(leg=leg, rule=rule):
                    r = self.run_with(lambda n, *a: dict(rule=rule, text=text) if n == leg else dict(self.OK)); self.always(r)
                    self.assertTrue(r.c.reason.startswith('FAILED: run B refused by name') if leg == 1 else 'rack check' in r.c.reason, r.c.reason); self.assertIn('rack check (leg %d: %s)' % (leg, text), r.c.reason); self.assertEqual((r.live.end_kind, r.live.refused_in), ('rule', state))
                    self.assertEqual(len(r.live.estimates), leg); self.assertEqual(r.live.played[-1]['seg'], seg); self.assertEqual(r.live.first_refusal, {})

    def test_time_of_the_corrected_leg_stays_in_the_record(self):
        """Correction and check are one calculation: what the planner side says about the time of the leg is recorded when the check accepts, refuses, or fails itself."""
        for check, state in ((lambda *a: dict(self.OK), 'done'), (lambda *a: dict(rule=3, text='no measurement of the slot: planted'), 'refused'), (lambda *a: 1 / 0, 'refused')):
            run = self.run_with(check, change=dict(correct1=dict(leg_time=TL.Refusals.TIME))); self.assertEqual((run.states[-1], TL.Refusals.times_of(run), TL.Refusals.lines_of(run)), (state, [TL.Refusals.TIME], [TL.Refusals.LINE]), run.c.reason)

    def test_error_of_the_check_is_an_error(self):
        def crash(*a): raise IndexError('planted')
        for check, words in ((crash, 'rack check: IndexError: planted'), (lambda *a: 7, 'rack check: TypeError'), (lambda *a: dict(rule=1, text='x'), 'not usable: rule 1'), (lambda *a: dict(rule=None, text='x'), 'not usable'), (lambda *a: dict(rule=0, text=''), 'rack check: KeyError'),
                             (lambda *a: dict(self.OK, reduced_mm=dict(self.OK['reduced_mm'], hand=float('nan'))), 'not usable: rule 0'), (lambda *a: (_ for _ in ()).throw(RBF.PathRefusal('grasp_contact', 'planted')), 'rack check: PathRefusal')):
            with self.subTest(words): r = self.run_with(check); self.always(r); self.assertIn(words, r.c.reason); self.assertEqual((r.live.end_kind, len(r.live.estimates)), ('error', 1)); self.assertEqual(r.live.rack_checks[-1]['rule'], 'error')

    def test_check_and_correction_share_one_slot(self):
        r = self.run_with(lambda *a: RL.time.sleep(.06) or dict(self.OK), change=dict(correct1=.06)); self.always(r); self.assertIn('correction, leg 1 late: computing time 0.1', r.c.reason); self.assertEqual(r.live.end_kind, 'rule'); self.assertGreater(r.live.rack_checks[-1]['sum_s'], .12); self.assertEqual(r.live.played[-1]['seg'], 'stage1')

    def test_limits_only_together_with_the_drift_rule(self):
        """No start with one of them alone: refuse without a number of the drift rule, or with a part of its own numbers. And in the run the drift rule always gets the smaller distances: without them it ends."""
        good = dict(TL.Start.GOOD, **{RL.RACK_CHECK: REFUSE}); self.assertEqual(RL.start_rules(good)['rack_check'], REFUSE)
        for name in ('TRIM_RUN_B_DRIFT_A_MM', 'TRIM_RUN_B_DRIFT_B_MM_S', 'TRIM_RUN_B_BODY_MOTION_MM', 'TRIM_RUN_B_ARM_LAG_MM'):
            with self.subTest(name), self.assertRaisesRegex(ValueError, name): RL.start_rules({k: v for k, v in good.items() if k != name})
        for bad in (None, {}, dict(self.OK['reduced_mm'], hand=None)): r = self.run_with(lambda *a: dict(self.OK, reduced_mm=bad)); self.assertEqual((r.live.end_kind, r.live.played[-1]['seg']), ('error', 'stage1'))

    def test_every_way_to_end_by_name(self):
        """The real decision with one planted fault at a time, through the driver: slot not seen, each side, shelf in both directions, depth in both directions, hand, and the drift rule with a small distance that only the picture shows."""
        D, none = Decide(), dict.fromkeys(RK.AXES, 0.)
        def check(at, reason='', front=None, **less):
            def f(leg, *a):
                seen = {k: v - (less.get(k.replace('+', '_plus').replace('-', '_minus'), 0.) if leg == at else 0.) for k, v in FAR.items()}
                n, text, reduced = RK.decide(leg, FAR, seen, dict(none, **(front or {}) if leg == at else none), D.L, reason if leg == at else ''); return dict(rule=n, text=text, reduced_mm=reduced)
            return f
        faults = [(dict(reason='slot itself not seen'), 'slot itself not seen'), (dict(part_y_plus=2.1), 'part_y+ planner'), (dict(part_y_minus=2.1), 'part_y- planner'), (dict(part_z_minus=3.), 'part_z- planner'), (dict(part_z_minus=-3.), 'mm less'),
                  (dict(front=dict(depth=4.6)), 'depth of the front end +4.60'), (dict(front=dict(depth=-4.6)), 'depth of the front end -4.60'), (dict(hand=2.1), 'hand planner')]
        for at, seg in ((1, 'stage1'), (2, 'leg1')):
            self.assertEqual(self.run_with(check(at)).states, TL.DOWN)
            for kw, words in faults:
                with self.subTest(at=at, words=words):
                    r = self.run_with(check(at, **kw)); self.always(r)
                    if at == 1 and 'hand' in kw: self.assertEqual(r.states, TL.DOWN, r.c.reason); continue      # stored only before leg 1
                    self.assertIn('rack check (leg %d: ' % at, r.c.reason); self.assertIn(words, r.c.reason); self.assertEqual((r.live.end_kind, r.live.played[-1]['seg'], len(r.live.estimates)), ('rule', seg, at))

    def test_no_picture_ends_by_name(self):
        r = self.run_with(lambda *a: dict(self.OK), no_frame=(2, 3)); self.always(r); self.assertEqual((r.states[-1], r.live.rack_checks, r.live.end_kind), ('refused', [], 'error')); self.assertIn('W refused at the image', r.c.reason)      # a camera that gives no picture is an error, as before

    def test_refused_correction_is_not_checked(self):
        n = []; r = self.run_with(lambda *a: n.append(1) or dict(self.OK), change=dict(correct1=[RBF.PathRefusal('grasp_contact', 'planted'), None])); self.assertEqual(r.states[-1], 'done', r.c.reason); self.assertEqual([x['rule'] for x in r.live.rack_checks], [None, 0, 0]); self.assertEqual(len(n), 2)


class Setting(unittest.TestCase):
    def test_refuse_needs_its_seven_numbers(self):
        self.assertEqual(RL.rack_setting({RL.RACK_CHECK: REFUSE}), REFUSE); self.assertEqual(RL.rack_limits(REFUSE), dict(side_mm=[2., 1.8], shelf_mm=[2.9, 2.], shelf_less_mm=2.9, depth_mm=4.5, hand_mm=1.7)); self.assertIsNone(RL.rack_limits('log')); self.assertIsNone(RL.rack_limits('off'))
        for v in ('refuse', 'refuse:', 'refuse:2,2', 'refuse:2;2.9,2,2.9;4.5,2', 'refuse:2,2;2.9,2;4.5,2', 'refuse:2,2;2.9,2,2.9;4.5', 'refuse:2,2;2.9,2,2.9', 'refuse:2,2;2.9,2,2.9;4.5,2;1', 'refuse:0,2;2.9,2,2.9;4.5,2', 'refuse:-2,2;2.9,2,2.9;4.5,2', 'refuse:nan,2;2.9,2,2.9;4.5,2', 'refuse:2,2;2.9,2,2.9;10.1,2', 'refuse:2,2;2.9,2,2.9;4.5,inf', 'refuse:a,2;3,4,5;6,7', 'Refuse:2,2;2.9,2,2.9;4.5,2'):
            with self.subTest(v), self.assertRaisesRegex(ValueError, 'must be off, log or refuse:'): RL.rack_setting({RL.RACK_CHECK: v})

    def test_off_log_and_nothing_else(self):
        for v, want in ((None, 'off'), ('', 'off'), ('off', 'off'), ('log', 'log')): self.assertEqual(RL.rack_setting({} if v is None else {RL.RACK_CHECK: v}), want)
        for v in ('on', 'Log', '1'):
            with self.assertRaisesRegex(ValueError, 'must be off, log or refuse:'): RL.rack_setting({RL.RACK_CHECK: v})

    def test_off_loads_neither_module(self):
        r = subprocess.run([sys.executable, '-B', '-W', 'ignore', '-c', 'import sys, trimstack; trimstack.__path__[:] = %r\nfrom trimstack import run_b_live, run_b_assembly\nprint([m for m in sys.modules if m.endswith(("rack_fit", "run_b_rack"))])' % list(sys.modules[__package__].__path__)],
                           capture_output=True, text=True, cwd=str(Path(sys.modules[__package__].__file__).parents[1])); self.assertEqual(r.stdout.strip(), '[]', r.stderr)


@unittest.skipUnless(RECORD and SETTINGS, 'needs TRIM_RUN_B_RECORD (run B r2 of seed 25, read only) and TRIM_RUN_B_RECORD_ENV (settings of its start)')
class Real(unittest.TestCase):
    """Real planner, hand fit and rack fit in the assembled parts, with the three pictures of run r2."""
    MORE = {}                                                # further settings, for classes of other modules that use these parts
    @classmethod
    def setUpClass(cls):
        from . import insert_cont as IC, motion, run_b_assembly as RA, run_b_start_check as SC, sensor_contract, slot_plan
        from .run_b_old_runs import OLD_KINDS, UP_TO_F1
        from .test_shared_design import shared_design
        env = dict(x.split('=', 1) for x in Path(SETTINGS).read_text().split('\0') if '=' in x); env.update(TRIM_LEG_LOAD='0', TRIM_RUN_B_DRIFT_A_MM='2.5', TRIM_RUN_B_DRIFT_B_MM_S='2', TRIM_RUN_B_BODY_MOTION_MM='1,1,1;1,1,1', TRIM_RUN_B_ARM_LAG_MM='0.5,0.1,0.8', TRIM_RUN_B_RACK_CHECK='log', TRIM_RUN_B_CPUS=','.join(str(k) for k in sorted(os.sched_getaffinity(0))))
        env.update(UP_TO_F1); env.update(cls.MORE); cls.enterClassContext(mock.patch.dict(os.environ, {'TRIM_WRIST_FIT': env['TRIM_WRIST_FIT']}))      # switch of the hand fit, as in the run
        folder = shared_design(RECORD)                       # once made, checked now; nothing is copied
        with tempfile.TemporaryDirectory() as d, mock.patch.object(sensor_contract, 'design_tree', lambda *a, **k: folder):
            design, order, library, dock = SC.policy_side(RECORD, d)
        cand, = [c for c in library['candidates'] if c['id'] == 'part1-83-66784-c80']; arm, cont = motion._Arm(design), SC.Cont(); kp, kd, lim = IC.arm_gains(arm.m, arm); cls.live = RA.start(cont, arm.m, design, order['source'], dock, dict(cand, T_world_hand=[]), (kp, kd), lim, env=env, turn_kinds=OLD_KINDS)
        assert cls.live is not None, cont.end
        cls.p = p = cls.live.p
        with open(RECORD + '/insert_log.json') as f: cls.b = b = json.load(f)['run_b']
        with np.load(RECORD + '/insert_inputs.npz') as z: t, J, A = z['t'][:, 0], z['joints'], z['attitude']
        at = lambda x: int(np.argmin(np.abs(t - x))); rec = b['rest_record']; p['base_anchor'](rec, J[at(rec['t'])], A[at(rec['t'])]); cls.path = p['plan'](p['plan_state'](p['stage1'], rec, J[at(34.062)], A[at(34.062)]), np.array(b['first_estimate']))
        leg1, = [x for x in b['played'] if x['seg'] == 'leg1']; q_stop = [float(v) for v in np.array(leg1['q'][-1])[:8]]; cls.cases, cls.plan_joints = [], p['posture'](J[at(34.062)])
        for n, e in enumerate(b['estimates']):
            with np.load(RECORD + '/run_b_wrist_%d.npz' % (n + 2)) as z: picture = dict(t=e['t_picture'], depth=z['depth'].copy(), joints=z['joints'].copy())
            leg = 1 if n == 0 else 2; cls.cases.append((leg, picture, np.array(e['W']), e, dict(leg=leg, q_now=None if leg == 1 else q_stop + [float(picture['joints'][p['held_q'][0]])], t_start=e['t'] + 1.)))

    def corrected(self, case, old=False):
        leg, picture, W, e, kw = case; now = self.p['posture'](picture['joints'])
        if old: now = dict(self.plan_joints, **({} if leg == 1 else dict(waist_roll_joint=now['waist_roll_joint'])))
        return self.p['correct'](self.path, e['base_shift'], W, e['t'], posture=dict(t=e['t_picture'], joints=now), **kw)

    def test_same_wrist_fit_object(self):
        fits = [c.cell_contents for c in self.p['picture_fit'].__closure__ if type(c.cell_contents).__name__ == 'WristFit']; self.assertIs(self.p['rack_check'].fit, fits[0]); self.assertIs(self.p['rack_check'].rack.est, fits[0])

    def test_with_the_joints_of_the_picture_and_with_those_of_the_plan(self):
        """Fixed planner: no disagreement at any of the three pictures. Old joints planted again, as in run r2: refused by rule 2 at the shelf, at the stop by about 5 mm."""
        check, sp = self.p['rack_check'], self.p['rack_check'].sp
        for case in self.cases:
            leg, picture, W, e, _ = case
            for old in (False, True):
                r = self.corrected(case, old); before = dict(r['margins_mm']); x = check(leg, picture, W, r); print('picture %.3f s, joints of the %s: planner %s, picture %s, rule %s %s; fit %.2f s, second pass %.3f s' % (picture['t'], 'plan' if old else 'picture', {k: round(v, 2) for k, v in before.items()}, {k: round(v, 2) for k, v in x['seen_mm'].items()}, x['rule'], x['text'], x['fit_s'], x['pass_s']))
                self.assertEqual(r['margins_mm'], before); self.assertTrue(x['fit']['ok'], x['fit']); self.assertEqual(x['t_picture'], e['t_picture']); print('     ' + RL.bend_text(x['fit'])); json.dumps(x['fit']['bend'])
                if old: self.assertEqual(x['rule'], 2); self.assertIn('part_z-', x['text']); self.assertGreater(x['excess_mm']['part_z-'], 3.5 if leg == 1 else 4.5)
                else: self.assertEqual(x['rule'], 0, x['text']); self.assertLess(max(x['excess_mm'][k] for k in RBF.SIDES), 1.5)
                path = r['path']; end = path['stop_row'] if leg == 1 else len(path['q']) - 1; again = sp.raw_distances(path['geo'], path, np.unique(np.r_[np.arange(0, end, RK.EVERY), end]))      # the rows are those of margins_mm, and the check has left the geometry as usable as before
                for k in RK.KEYS: self.assertAlmostEqual(again[k], before[k], places=6)

    def test_refuse_on_the_three_pictures(self):
        """The pictures of run r2 with the numbers of REFUSE: accepted with the joints of the picture, refused with the old joints of the plan; without a picture of the slot refused. The record holds the pose difference of the front end."""
        check = self.p['rack_check']
        with mock.patch.object(check, 'limits', RL.rack_limits(REFUSE)):
            for case in self.cases:
                leg, picture, W, e, _ = case; r = self.corrected(case); x = check(leg, picture, W, r); print('picture %.3f s, refuse: rule %s %s; front end %s mm, with the joints of the picture %s mm, turn %s deg' % (picture['t'], x['rule'], x['text'], x['front_mm'], x['front_joints_of_the_picture_mm'], x['turn_deg']))
                self.assertEqual(x['rule'], 0, x['text']); self.assertEqual(x['reduced_mm'], {k: min(r['margins_mm'][k], x['seen_mm'][k]) for k in RK.KEYS}); self.assertLess(max(abs(x['front_mm'][k]) for k in RK.AXES), 2.); json.dumps(x)
                x = check(leg, picture, W, self.corrected(case, True)); self.assertEqual(x['rule'], 2, x)
                with mock.patch.object(check.rack, 'after_hand_fit', return_value=dict(ok=False, rack_ok=True, reason='slot itself not seen')): self.assertEqual(check(leg, picture, W, r)['text'], 'no measurement of the slot: slot itself not seen')

    def test_shift_of_the_part_between_picture_and_row_0(self):
        """The measured state itself: nothing. Pelvis 1 mm lower, 0.7 mm to the divider, 0.6 mm to the wall: exactly that. Waist pitch 1 mrad: 0.4 to 0.8 mm at the shelf. An arm joint 1 mrad off is seen too."""
        leg, picture, W, e, _ = self.cases[1]; r = self.corrected(self.cases[1])['path']; j = np.array(picture['joints'], float); j[self.p['arm_q']] = r['q'][0]; shift = self.p['part_shift']; still = np.zeros(6)
        far = lambda d: max(abs(v) for v in d.values()); self.assertEqual(set(shift(r, j, still)), set(RBF.SIDES)); self.assertLess(far(shift(r, j, still)), 1e-6)
        for b, side, mm in (((0, 0, -1e-3), 'part_z-', 1.), ((0, -.7e-3, 0), 'part_y-', .7), ((0, .6e-3, 0), 'part_y+', .6)): d = shift(r, j, np.r_[b, 0., 0., 0.]); self.assertAlmostEqual(d[side], mm, places=6); self.assertEqual(max(d, key=d.get), side)
        m = self.live.p['part_shift'].__closure__; m = [c.cell_contents for c in m if type(c.cell_contents).__name__ == 'MjModel'][0]; k = int(m.joint('waist_pitch_joint').qposadr[0]) - 7; q = j.copy(); q[k] += 1e-3; low = shift(r, q, still)
        q[k] -= 2e-3; high = shift(r, q, still); print('waist pitch +/- 1 mrad, part towards the shelf %.2f / %.2f mm' % (low['part_z-'], high['part_z-'])); self.assertTrue(.4 < low['part_z-'] < .8, low); self.assertLess(high['part_z-'], 0.)
        q = j.copy(); q[self.p['arm_q'][0]] += 1e-3; self.assertGreater(far(shift(r, q, still)), .1)

    def test_turn_of_the_pelvis_moves_the_part(self):
        """Pitch, roll and yaw of 0.19 deg alone and together, against the outer points of the part turned about the pelvis here, without the kinematics of the program."""
        from scipy.spatial.transform import Rotation as R
        leg, picture, W, e, _ = self.cases[1]; r = self.corrected(self.cases[1])['path']; sp = self.p['rack_check'].sp; j = np.array(picture['joints'], float); j[self.p['arm_q']] = r['q'][0]; R0, p0 = sp.quat_R(r['pelvis_quat']), np.asarray(r['pelvis_pos'], float)
        p, H, _ = r['geo'].fk(np.asarray(r['q'][:1], float), dict(r['posture'], waist_roll_joint=float(np.ravel(r['lean_rows'])[0])), sp.rigid(R0, p0)); T = sp.rigid(H[0], p[0]) @ W; c = r['cad'].hull @ T[:3, :3].T + T[:3, 3]
        for name, turn, side, least in (('pitch', (0., .19, 0.), 'part_z-', 2.), ('roll', (.19, 0., 0.), None, .3), ('yaw', (0., 0., .19), None, .3), ('all', (.19, -.1, .15), None, .3)):
            b = np.radians(turn); d = 1e3 * ((c - p0) @ R.from_euler('zyx', [b[2], b[1], b[0]]).as_matrix().T - (c - p0)); want = {'part_z-': (-d[:, 2]).max(), 'part_y-': (-d[:, 1]).max(), 'part_y+': d[:, 1].max()}; got = self.p['part_shift'](r, j, np.r_[0., 0., 0., b])
            print('%-5s 0.19 deg: part towards shelf / divider / opposite wall %s mm' % (name, ' / '.join('%.2f' % got[k] for k in RBF.SIDES))); self.assertGreater(max(abs(v) for v in want.values()), least)
            for k in RBF.SIDES: self.assertAlmostEqual(got[k], want[k], places=6, msg=(name, k))
            if side: self.assertGreater(got[side], least)

    def test_row_0_and_faults(self):
        case = self.cases[1]; leg, picture, W, e, _ = case; check = self.p['rack_check']; r = self.corrected(case); kept = {}

        def pass_(geo, new, rows): kept.update(new=new, rows=rows); return {k: 5. for k in RK.KEYS}
        with mock.patch.object(check.sp, 'raw_distances', side_effect=pass_) as m: x = check(leg, picture, W, r)
        self.assertEqual(len(m.call_args.args), 3); self.assertEqual(m.call_args.kwargs, {})                # without low
        n, sp = kept['new'], check.sp; p, R, _ = r['path']['geo'].fk(np.asarray(n['q'][:1], float), dict(n['posture'], waist_roll_joint=float(n['lean_rows'][0])), sp.rigid(sp.quat_R(n['pelvis_quat']), n['pelvis_pos'])); self.assertLess(np.abs(sp.rigid(R[0], p[0]) @ W @ np.array(x['fit']['T_part_slot']) - np.eye(4)).max(), 1e-9)
        with self.assertRaisesRegex(ValueError, 'another part pose'): check(leg, picture, W + np.eye(4) * 1e-9, r)
        for answer in (dict(ok=False, reason='second solution'), dict(ok=True), dict(ok=True, T_part_slot=np.full((4, 4), np.nan)), dict(ok=True, T_part_slot=np.eye(3)), dict(ok=1, reason='x', T_part_slot=np.eye(4))):
            with mock.patch.object(check.rack, 'after_hand_fit', return_value=answer): self.assertEqual(check(leg, picture, W, r)['rule'], 3, answer)


if __name__ == '__main__':
    unittest.main()
