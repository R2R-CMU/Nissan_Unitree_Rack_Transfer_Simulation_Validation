"""Goal choice of the planner with body motion and lag of the arm, and a higher goal at the 0.20 m stop (run_b_planner.set_goal_choice). Both are off without a setting.
The first two classes always run; the last one needs the record of run r2 and the packages of a run, as test_run_b_rack. Run: python -B -m trimstack.test_run_b_goal"""
import types
import unittest

import numpy as np

from . import run_b_flow as RBF
from . import run_b_live as RL
from . import run_b_planner as RBP
from . import test_run_b_live as TL
from . import test_run_b_rack as TR
from .test_run_b_planner import Planner, TWO, make

ZERO = ((0.,) * 3,) * 2
STOP, END = .2, .462


def module():
    """A planner module with the one function that is replaced: it keeps what it was asked and answers a goal."""
    asked = []

    def choose(T_now, W, part_thin, hand_thin, slot, x0, x1, clock, **kw):
        asked.append(dict(slot={k: (np.array(a), np.array(b)) for k, (a, b) in slot.items()}, x1=x1, kw=kw)); return dict(z=1.05, height_mm=3., side=.1)
    return types.SimpleNamespace(choose=choose, STOP_FRONT=STOP, END_FRONT=END, asked=asked)


def slot():
    return {k: (np.array([0., 1., 2.]), np.array([3., 4., 5.])) for k in ('target_row1_shelf', 'target_divider_D01', 'target_cheek0_1', 'target_header')}


ask = lambda sp, x1, s=None, **kw: sp.choose(None, None, None, None, slot() if s is None else s, 0., x1, None, **kw)


class Choice(unittest.TestCase):
    def test_off_is_the_function_of_the_planner(self):
        sp = module(); own = sp.choose; RBP.set_goal_choice(sp); self.assertIs(sp.choose, own)
        RBP.set_goal_choice(sp, ZERO, 0.); self.assertIsNot(sp.choose, own); RBP.set_goal_choice(sp); self.assertIs(sp.choose, own)
        RBP.set_goal_choice(types.SimpleNamespace())          # nothing asked, nothing needed

    def test_each_side_and_leg_by_its_own_number(self):
        """Shelf from above lower face up, divider towards the part, opposite wall towards the part; the slot of the caller stays as it is, and so do the arguments."""
        sp = module(); taken = ((1., 2., 3.), (4., 5., 6.)); RBP.set_goal_choice(sp, taken)
        for x1, (shelf, divider, wall) in ((STOP, taken[0]), (END, taken[1])):
            s = slot(); g = ask(sp, x1, s, low_mm=2., kept=None); got = sp.asked[-1]; self.assertEqual((got['x1'], got['kw']), (x1, dict(low_mm=2., kept=None))); self.assertEqual(g, dict(z=1.05, height_mm=3., side=.1))
            want = slot(); want['target_row1_shelf'][1][2] += 1e-3 * shelf; want['target_divider_D01'][1][1] += 1e-3 * divider; want['target_cheek0_1'][0][1] -= 1e-3 * wall
            for k in want:
                for a, b, c in zip(got['slot'][k], want[k], range(2)): np.testing.assert_array_equal(a, b, '%s %d' % (k, c))
                for a, b in zip(s[k], slot()[k]): np.testing.assert_array_equal(a, b)

    def test_lift_only_at_the_stop_and_never_twice(self):
        sp = module(); own = sp.choose
        for _ in range(3): RBP.set_goal_choice(sp, ((1., 1., 1.),) * 2, 6.)
        n = len(sp.asked); g = ask(sp, STOP); self.assertEqual(len(sp.asked), n + 1); self.assertIs(sp.choose.released, own)
        self.assertAlmostEqual(g['z'], 1.056, places=12); self.assertEqual((g['height_mm'], g['lift_mm']), (9., 6.)); self.assertAlmostEqual(sp.asked[-1]['slot']['target_row1_shelf'][1][2], 5.001, places=12)
        self.assertEqual(ask(sp, END), dict(z=1.05, height_mm=3., side=.1))
        RBP.set_goal_choice(sp, None, 4.); g = ask(sp, STOP); self.assertAlmostEqual(g['z'], 1.054, places=12); self.assertEqual(sp.asked[-1]['slot']['target_row1_shelf'][1][2], 5.)      # the lift alone does not narrow the slot

    def test_another_planner_is_refused(self):
        for lost in ('choose', 'STOP_FRONT', 'END_FRONT'):
            sp = module(); delattr(sp, lost)
            for kw in (dict(taken_mm=ZERO), dict(lift_mm=1.)):
                with self.assertRaisesRegex(RBF.PathRefusal, 'planner not released'): RBP.set_goal_choice(sp, **kw)
        sp = module(); RBP.set_goal_choice(sp, ZERO)
        with self.assertRaisesRegex(RBF.PathRefusal, 'front depth 0.3 m'): ask(sp, .3)

    def test_the_planner_gets_what_the_flow_subtracts(self):
        """make_planner: body motion plus lag per side and leg, only when it is switched on."""
        drift = dict(TWO, body_mm=((5.5, .1, 2.), (.7, .2, .9)), lag_mm=(.5, .1, .8))

        def planner():
            sp = Planner(); own = module(); sp.__dict__.update(choose=own.choose, STOP_FRONT=STOP, END_FRONT=END); return sp, own
        for goal in (None, dict(body=False, lift_mm=0.)): sp, own = planner(); make(sp, drift=drift, goal=goal); self.assertIs(sp.choose, own.choose)
        sp, own = planner(); make(sp, drift=drift, goal=dict(body=True, lift_mm=6.)); base = slot()
        for x1, (shelf, divider, wall) in ((STOP, (6., .2, 2.8)), (END, (1.2, .3, 1.7))):
            g = ask(sp, x1); s = own.asked[-1]['slot']; got = [1e3 * (s['target_row1_shelf'][1][2] - base['target_row1_shelf'][1][2]), 1e3 * (s['target_divider_D01'][1][1] - base['target_divider_D01'][1][1]), 1e3 * (base['target_cheek0_1'][0][1] - s['target_cheek0_1'][0][1])]
            np.testing.assert_allclose(got, (shelf, divider, wall), atol=1e-9); self.assertEqual(g.get('lift_mm'), 6. if x1 == STOP else None)
        with self.assertRaisesRegex(RBF.PathRefusal, 'planner not released'): make(Planner(), drift=drift, goal=dict(body=True, lift_mm=0.))


class Settings(unittest.TestCase):
    def test_settings(self):
        env = TL.Start.GOOD; self.assertEqual(RL.start_rules(env)['goal'], dict(body=False, lift_mm=0.)); self.assertEqual(RL.start_rules(dict(env, TRIM_RUN_B_GOAL_BODY='0', TRIM_RUN_B_STOP_LIFT_MM='0'))['goal'], dict(body=False, lift_mm=0.))
        self.assertEqual(RL.start_rules(dict(env, TRIM_RUN_B_GOAL_BODY='1', TRIM_RUN_B_STOP_LIFT_MM='6'))['goal'], dict(body=True, lift_mm=6.)); self.assertEqual(RL.goal_rules(dict(TRIM_RUN_B_STOP_LIFT_MM='15')), dict(body=False, lift_mm=15.))
        for k, bad in (('TRIM_RUN_B_GOAL_BODY', ('2', 'on', 'True', ' 1')), ('TRIM_RUN_B_STOP_LIFT_MM', ('-1', '15.1', 'nan', 'inf', 'x', 'OPEN'))):
            for v in bad:
                with self.subTest((k, v)), self.assertRaisesRegex(ValueError, k): RL.start_rules(dict(env, **{k: v}))


@unittest.skipIf(TR.Real.__dict__.get('__unittest_skip__', False), getattr(TR.Real, '__unittest_skip_why__', ''))
class RealPlanner(unittest.TestCase):
    """The parts of a run with both settings on, real planner, the three pictures of run r2."""
    MORE = dict(TRIM_RUN_B_BODY_MOTION_MM='5.5,0.1,2.0;0.7,0.1,0.9', TRIM_RUN_B_GOAL_BODY='1', TRIM_RUN_B_STOP_LIFT_MM='6')
    setUpClass = classmethod(TR.Real.setUpClass.__func__)

    def plan_and_corrections(self):
        """The first plan and all three corrections with the goal choice that is set now; leg 2 starts where the new leg 1 ends."""
        path, out = self.p['plan'](self.state, np.array(self.b['first_estimate'])), []
        for leg, picture, W, e, kw in self.cases:
            if leg == 2: kw = dict(kw, q_now=[float(v) for v in out[0]['path']['q'][out[0]['path']['stop_row']]] + [float(picture['joints'][self.p['held_q'][0]])])
            out.append(self.p['correct'](path, e['base_shift'], W, e['t'], posture=dict(t=e['t_picture'], joints=self.p['posture'](picture['joints'])), **kw))
        return path, out

    def setUp(self):
        self.sp = self.p['rack_check'].sp; self.set_now = self.sp.choose; self.addCleanup(setattr, self.sp, 'choose', self.set_now)
        import json
        with open(TR.RECORD + '/insert_log.json') as f: rec = json.load(f)['run_b']['rest_record']
        with np.load(TR.RECORD + '/insert_inputs.npz') as z: t, J, A = z['t'][:, 0], z['joints'], z['attitude']
        at = lambda x: int(np.argmin(np.abs(t - x))); self.p['base_anchor'](rec, J[at(rec['t'])], A[at(rec['t'])]); self.state = self.p['plan_state'](self.p['stage1'], rec, J[at(34.062)], A[at(34.062)])

    def same(self, a, b):
        x, y = a['path'], b['path']; self.assertEqual(a.get('margins_mm'), b.get('margins_mm'))
        for k in ('q', 'lean_rows'): self.assertTrue(np.array_equal(np.asarray(x[k]), np.asarray(y[k])), k)

    def height_at_the_stop(self, r):
        n = r['path']; k = n['stop_row']; p, R, _ = n['geo'].fk(np.asarray(n['q'][k:k + 1], float), dict(n['posture'], waist_roll_joint=float(np.asarray(n['lean_rows'])[k])), self.sp.rigid(self.sp.quat_R(n['pelvis_quat']), n['pelvis_pos'])); return float((self.sp.rigid(R[0], p[0]) @ n['W'])[2, 3])

    def test_settings_reach_the_planner_and_the_log(self):
        self.assertTrue(hasattr(self.set_now, 'released')); self.assertEqual(self.live.summary()['goal_choice'], dict(body=True, lift_mm=6.)); self.assertEqual(self.set_now.released.__module__.split('.')[-1], 'slot_plan')

    def test_without_motion_and_lift_nothing_changes(self):
        """The wrapped rule with zeros against the function of the planner: plan and all three corrections are the same to the last bit."""
        RBP.set_goal_choice(self.sp); plain, before = self.plan_and_corrections(); self.assertFalse(hasattr(self.sp.choose, 'released'))
        RBP.set_goal_choice(self.sp, ZERO, 0.); self.assertTrue(hasattr(self.sp.choose, 'released')); zero, after = self.plan_and_corrections()
        self.same(plain, zero); [self.same(a, b) for a, b in zip(before, after)]

    def test_the_smallest_reserve_becomes_larger(self):
        """After the subtraction of the flow. Leg 1 of r2: body motion and lag alone take 6.0 mm at the shelf; the choice that knows it leaves at least 2 mm more than the one that does not. With the lift the goal at the stop is 6 mm higher."""
        drift = self.live.summary()['drift_rule']; taken = [RBF.side_motion(drift, leg) for leg in (1, 2)]
        least = lambda r, leg: min(r['margins_mm'][k] - v for k, v in zip(RBF.SIDES, taken[leg - 1])); out = {}
        for name, a in (('own', (None, 0.)), ('body', (taken, 0.)), ('body and lift', (taken, 6.))): RBP.set_goal_choice(self.sp, *a); out[name] = self.plan_and_corrections()[1]
        for name, x in out.items(): print('%-14s' % name, 'smallest distance left after body and lag, legs 1, 2, 2: %s mm; height at the stop %.2f mm' % ([round(least(r, c[0]), 2) for r, c in zip(x, self.cases)], 1e3 * self.height_at_the_stop(x[0])))
        self.assertGreater(least(out['body'][0], 1), least(out['own'][0], 1) + 2.); self.assertGreater(least(out['body and lift'][2], 2), least(out['own'][2], 2) + 2.)
        self.assertAlmostEqual(1e3 * (self.height_at_the_stop(out['body and lift'][0]) - self.height_at_the_stop(out['body'][0])), 6., delta=.3)


if __name__ == '__main__':
    unittest.main()
