"""Grip watch (grip_watch.py) and its places in the carry, the walk and run B. No simulation step. Needs TRIM_ROOT. The cases on the whole call path stand in test_grip_watch_mission. Run: python -B -m trimstack.test_grip_watch"""
import unittest
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np

from . import carry as CA, grip_watch as GW, insert_cont as IC, motion, navigation as NAV, run_b_live as RL, test_run_b_live as TL

ROOT = TL.ROOT if hasattr(TL, 'ROOT') else __import__('os').environ.get('TRIM_ROOT')
LOSS = 'opposed finger load lost at 1.000 s in a test'
TL_FINGERS = np.linspace(-.6, .6, 7)      # finger targets for the real watch beside the rig, whose own encoders have no fingers


@unittest.skipIf(ROOT is None, 'TRIM_ROOT unset')
class Watch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from pathlib import Path
        cls.arm = motion._Arm(Path(ROOT)); cls.target = np.linspace(-.4, .4, 43); cls.hand = np.array(cls.arm.order)[-7:]

    def joints(self, errors):
        """43 encoder angles, the seven of the right hand this far from their targets (order of the actuators: thumb, index, middle)."""
        j = np.zeros(43); j[self.arm.order] = self.target; j[self.hand] -= errors; return j

    def watch(self, first=None, errors=.02):
        w = GW.GripWatch(self.arm, self.target, 0.); w.pick_effort = w.effort_of(self.joints(np.full(7, errors))) if first is None else first; return w

    def test_fires_with_the_pick_on_the_same_tick(self):
        """The same encoder values through motion.Pick.step in the state 'hold for visual check' and through the watch: every effort equal, bit for bit, and the loss on the same tick. Random walks around the limit, so that many of them come back above it."""
        fired, came_back = 0, 0
        for seed in range(12):
            r = np.random.default_rng(seed); p = motion.Pick.__new__(motion.Pick); rows = np.vstack([self.target, self.target])
            p.__dict__.update(arm=self.arm, done=False, path=[('hold for visual check', 1e9, rows, np.zeros((2, 43)))], index=0, t=0., lost=0., obstruction=0., reason='', phase='', grip_effort=0., stop_index=None, reanchor_mm=None)
            w, below = self.watch(0.), 0; e = np.full(7, .0047)
            for k in range(1500):
                e = np.clip(e + r.normal(size=7) * 4e-5, 0., .02); j = self.joints(e); before = w.lost_s; p.step(j, np.zeros(43), np.array([1., 0., 0., 0.]))
                if k == 0: w.pick_effort = p.grip_effort
                found = w.tick(k * 1e-3, j, self.target, 'x'); self.assertEqual(w.effort, p.grip_effort); self.assertEqual(found, p.done, (seed, k)); came_back += before > 0. and w.lost_s == 0.
                if found: self.assertTrue(w.loss and p.reason == 'opposed finger load lost'); fired += 1; break
        self.assertGreater(fired, 2); self.assertLess(fired, 12); self.assertGreater(came_back, 20)

    def test_time_and_limit(self):
        """Fires at tick 65 below the limit (the pick's sum of 0.001 s, not a counter), one tick above in between starts again; just at the limit it does not count."""
        low, high = self.joints(np.full(7, .0044)), self.joints(np.full(7, .0046))
        w = self.watch(errors=.0044); n = next(k for k in range(1, 200) if w.tick(k * 1e-3, low, self.target, 'x')); self.assertEqual(n, 65)
        w = self.watch(errors=.0044); self.assertFalse(any(w.tick(k * 1e-3, high if k % 64 == 0 else low, self.target, 'x') for k in range(1, 1000)))
        w = self.watch(errors=.02); self.assertFalse(any(w.tick(k * 1e-3, self.joints(np.full(7, .0046)) if k else self.joints(np.full(7, .02)), self.target, 'x') for k in range(1000))); self.assertIn('present until the end (smallest effort 0.046 Nm)', w.words())
        w = self.watch(errors=.02)                                                          # below the limit, but no loss: the end text does not say that the load was there until the end
        for k in range(300): self.assertFalse(w.tick(k * 1e-3, self.joints(np.full(7, .02 if k < 100 or 140 <= k < 236 else .001)), self.target, 'x'))
        self.assertEqual(w.words(), 'opposed finger load below 0.045 Nm for up to 0.064 s, no loss by the rule (more than 0.065 s), below it at the end of the run (smallest effort 0.010 Nm)'); self.assertAlmostEqual(w.record()['longest_below_s'], .064, places=9)
        w.tick(.300, high, self.target, 'x'); self.assertNotIn('at the end of the run', w.words()); self.assertNotIn('present', w.words())
        for lost in ((0, 1, 2), (3, 4, 5, 6)):                                              # the thumb alone, both fingers alone
            e = np.full(7, .03); e[list(lost)] = 0.; w = self.watch(errors=.03); w.tick(0., self.joints(np.full(7, .03)), self.target, 'x'); self.assertTrue(any(w.tick(k * 1e-3, self.joints(e), self.target, 'x') for k in range(1, 70)))
        for one in (3, 4, 5, 6): e = np.zeros(7); e[[0, one]] = .03; w = self.watch(0.); w.pick_effort = w.effort_of(self.joints(e)); self.assertGreater(w.pick_effort, .29); self.assertFalse(any(w.tick(k * 1e-3, self.joints(e), self.target, 'x') for k in range(200)))      # one loaded finger is enough: a part on two fingers is not seen

    def test_the_first_effort_is_that_of_the_pick(self):
        """Exchanged index and middle finger, another gain or another target: found at the first tick, not a loss. Without the comparison the watch would stay silent. Limit: exchanged fingers change the effort only while they are the weaker
        side (as in f2); with a weaker thumb this comparison sees nothing, then only the comparison with the pick tick by tick (first test) does."""
        thumb = np.array([.02, .02, .015, .011, .013, .031, .029]); w = self.watch(0.); w.pick_effort = w.effort_of(self.joints(thumb)); w.order = w.order[[0, 1, 2, 5, 6, 3, 4]]; self.assertFalse(w.tick(0., self.joints(thumb), self.target, 'x'))
        e = np.array([.03, .02, .025, .011, .013, .021, .019]); w = self.watch(0.); w.pick_effort = w.effort_of(self.joints(e)); self.assertFalse(w.tick(0., self.joints(e), self.target, 'x')); self.assertEqual(w.first, w.pick_effort)
        for name in ('order', 'kp', 'target'):
            w = self.watch(0.); w.pick_effort = w.effort_of(self.joints(e))
            if name == 'order': w.order = w.order[[0, 1, 2, 5, 6, 3, 4]]
            elif name == 'kp': w.kp = w.kp * (1 + 1e-12)
            else: w.target = w.target + 1e-9
            given = w.target.copy() if name == 'target' else self.target
            with self.subTest(name): self.assertTrue(w.tick(0., self.joints(e), np.r_[np.zeros(36), given[-7:]], 'x')); self.assertFalse(w.loss); self.assertIn('at the end of the pick', w.reason)

    def test_missing_values_and_changed_targets(self):
        """An encoder value that is not finite neither counts nor resets. Another target is a finding, also a change of one unit in the last place."""
        low = self.joints(np.full(7, .001)); blind = low.copy(); blind[self.hand[2]] = np.nan; w = self.watch(errors=.001); n = []
        for k in range(200):
            if w.tick(k * 1e-3, blind if 30 <= k < 50 else low, self.target, 'x'): n.append(k)
        self.assertEqual((n, w.blind), ([65 + 20 - 1], 20))
        other = self.target.copy(); other[-1] = np.nextafter(other[-1], 1.); w = self.watch(); self.assertFalse(w.tick(0., self.joints(np.full(7, .02)), self.target, 'x')); self.assertTrue(w.tick(.001, self.joints(np.full(7, .02)), other, 'x')); self.assertIn('finger targets changed', w.reason); self.assertFalse(w.loss)
        self.assertFalse(w.tick(.002, low, self.target, 'x')); self.assertIn('0.001 s', w.reason)                  # the first finding stays
        arm_moves = self.target.copy(); arm_moves[:36] += .1; w = self.watch(); w.tick(0., self.joints(np.full(7, .02)), self.target, 'x'); self.assertFalse(w.tick(.001, self.joints(np.full(7, .02)), arm_moves, 'x'))      # only the fingers

    def test_switch(self):
        self.assertEqual([GW.watch_rule(e) for e in ({}, {GW.SWITCH: ''}, {GW.SWITCH: '0'}, {GW.SWITCH: '1'}, {GW.SWITCH: '1', 'TRIM_CARRY_SQUEEZE': '0', 'TRIM_CARRY_GRIP_EFFORT': '0', 'TRIM_CARRY_INDEX_SQUEEZE': '0.0'})], [False, False, False, True, True])
        for e in ({GW.SWITCH: 'on'}, *({GW.SWITCH: '1', k: v} for k in GW.MOVES_TARGETS for v in ('0.1', '1', '-1', 'x'))):
            with self.subTest(e), self.assertRaisesRegex(ValueError, 'TRIM_RUN_B_GRIP_WATCH'): GW.watch_rule(e)
        for k in GW.MOVES_TARGETS: self.assertFalse(GW.watch_rule({k: '1'}))                   # with the watch off nothing is new
        if hasattr(TL, 'Start'):
            good = dict(TL.Start.GOOD); RL.start_rules(good); RL.start_rules(dict(good, **{GW.SWITCH: '1'}))
            with self.assertRaisesRegex(ValueError, 'needs TRIM_CARRY_SQUEEZE'): RL.start_rules(dict(good, **{GW.SWITCH: '1', 'TRIM_CARRY_SQUEEZE': '0.2'}))


class Loss(TL.Rig):
    """Rig with a finding of the watch at a planned moment: (state, seconds after it), handed over as the carry does it, before the step of the same tick."""
    plant, at, more, kind, errors, other = None, None, (), True, (), False      # other: another refusal at the same tick instead of the finding

    def tick(self):
        t = self.k * 1e-3
        if self.live.grip_watch is None: self.live.grip_watch = NS(words=lambda: '' if self.at is not None else 'opposed finger load present until the end (smallest effort 0.200 Nm)', record=lambda: dict(finding='x' if self.at else ''))
        if self.plant is not None and self.at is None:
            t0 = 0. if self.plant[0] == 'wait' else next((e[0] for e in self.live.events if e[1] == self.plant[0]), None)
            if t0 is not None and t >= t0 + self.plant[1] - 1e-9:
                self.live.errors.extend(self.errors); self.seen = (len(self.live.jobs), len(self.live.played), len(self.wrist_calls)); self.live.conn.refuse('planted: another refusal', True) if self.other else self.live.grip_finding(t, LOSS, self.kind); self.at = t
        return super().tick()


@unittest.skipIf(TL.MODEL is None, 'TRIM_ROOT unset')
class Driver(TL.Case):
    def play(self, plant, **kw):
        attr = {k: kw.pop(k) for k in ('kind', 'errors', 'other') if k in kw}
        with self.short():
            r = Loss(**kw); r.plant = plant; r.__dict__.update(attr); r.run()
        self.always(r); return r

    def test_loss_in_every_state_ends_by_name(self):
        """Refused in the same tick, the arm stops within its ramp, no path, picture, correction or result after it, the end is a rule and the text names the loss and does not say that nobody measured it. Control: the same run without a loss comes to the end."""
        control = self.play(None); self.assertEqual(control.states, TL.DOWN); self.assertIn('fingers not opened by the program; opposed finger load present until the end (smallest effort 0.200 Nm); NOT released, NOT placed', control.c.reason); self.assertNotIn('not measured', control.c.reason)
        for i, (state, after) in enumerate((('rest', .01), ('plan', .05), ('stage1', .1), ('correct', .02), ('entry', .1), ('stop_image', .01), ('correct_stop', .02), ('done', .1))):
            with self.subTest(state):
                r = self.play((state, after)); self.assertEqual(r.states, TL.DOWN[:i + 1] + ['refused']); self.assertEqual(next(e[0] for e in r.live.events if e[1] == 'refused'), round(r.at, 3)); self.assertEqual((r.live.end_kind, r.live.refused_in), ('rule', state))
                self.assertIn(LOSS, r.c.reason); self.assertNotIn('not measured', r.c.reason); self.assertTrue(r.c.reason.startswith('run B stopped by name in the slot; ' if state in RL.AFTER_STOP else 'FAILED: run B refused by name: '), r.c.reason)
                self.assertEqual((len(r.live.played), len(r.wrist_calls)), r.seen[1:]); new = [j.name for j in r.live.jobs[r.seen[0]:]]; self.assertIn(new, ([], [RL.REST_JOB]) if state == 'rest' else ([],));      # the hook finishes its rest measurement after every refusal; nobody takes the result
                before = [o for o in control.out if o[0] < r.at - 1e-9]
                for a, b in zip(before, r.out): self.assertTrue(np.array_equal(a[1], b[1]) if a[1] is not None else b[1] is None); self.assertTrue(np.array_equal(a[2], b[2]) if a[2] is not None else b[2] is None)
                q = np.array([o[4] for o in r.out if o[4] is not None and o[0] >= r.at + RL.STOP_RAMP_S + .002]); self.assertEqual(np.abs(np.diff(q, axis=0)).max() if len(q) > 1 else 0., 0.)

    def test_other_refusal_starts_the_same_calculations(self):
        """Control for the rest measurement that the hook still finishes after a loss in the state rest: another refusal at the same tick gives the same list of calculations, the same torques and the same targets, in every state."""
        for state, after in (('rest', .01), ('plan', .05), ('stage1', .1), ('entry', .1), ('stop_image', .01)):
            with self.subTest(state):
                a, b = self.play((state, after)), self.play((state, after), other=True); self.assertEqual([j.name for j in a.live.jobs], [j.name for j in b.live.jobs]); self.assertEqual((a.states, len(a.out)), (b.states, len(b.out)))
                for x, y in zip(a.out, b.out):
                    for i in (1, 2, 4): self.assertTrue(x[i] is None and y[i] is None or np.array_equal(x[i], y[i]), (x[0], i))

    def test_a_real_watch_changes_nothing_while_nothing_is_lost(self):
        """The real class, fed at every tick before the step, against the driver without a watch: every torque, target, state, calculation and time equal; only the end text and the entry in the log differ."""
        from pathlib import Path
        arm = motion._Arm(Path(ROOT)); hand = np.array(arm.order)[-7:]

        class Watched(TL.Rig):
            def tick(self):
                w = self.live.grip_watch
                if w is None: target = np.zeros(43); target[-7:] = TL_FINGERS; w = self.live.grip_watch = GW.GripWatch(arm, target, 0.); self.target = target; self.j = np.zeros(43); self.j[hand] = TL_FINGERS - .02; w.pick_effort = w.effort_of(self.j)
                if w.tick(self.k * 1e-3, self.j, self.target, self.live.conn.state): raise AssertionError(w.reason)
                return super().tick()
        with self.short(): off = TL.Rig().run()
        with self.short(): on = Watched().run()
        self.assertEqual((on.states, on.live.events, [j.name for j in on.live.jobs], len(on.out)), (off.states, off.live.events, [j.name for j in off.live.jobs], len(off.out)))
        for x, y in zip(on.out, off.out):
            for i in (1, 2, 4): self.assertTrue(x[i] is None and y[i] is None or np.array_equal(x[i], y[i]), (x[0], i))
        self.assertEqual(on.live.grip_watch.ticks, len(on.out)); a, b = on.live.summary(), off.live.summary(); self.assertEqual(set(a) - set(b), {'grip_watch'}); self.assertIn('opposed finger load present until the end', on.c.reason); self.assertIn('not measured', off.c.reason)

    def test_kind_of_the_end_and_the_first_reason(self):
        """An earlier error of a picture does not make an error of the loss; changed targets are an error, not a limit; before the take-over the refusal waits for the driver; after another refusal that one stays first and the loss is added."""
        self.assertEqual(self.play(('entry', .1), errors=[(1., 'planted picture error')]).live.end_kind, 'rule'); self.assertEqual(self.play(('entry', .1), kind=False).live.end_kind, 'error')
        r = self.play(('wait', 0.)); self.assertEqual((r.states, r.live.end_kind), (['refused'], 'rule')); self.assertTrue(r.c.reason.startswith('FAILED: run B refused by name: ' + LOSS), r.c.reason)
        first = self.play(None, wrist=lambda n: ValueError('planted picture')); r = self.play(('refused', .05), wrist=lambda n: ValueError('planted picture')); self.assertEqual((r.live.end_kind, r.states), (first.live.end_kind, first.states)); self.assertEqual(r.c.reason, first.c.reason + '; during the hold: ' + LOSS)

    def test_end_by_something_else_keeps_the_loss_in_front(self):
        """A fall after the loss: the loss stays in front, after another refusal that one and then the loss, and the kind of the end is no rule any more. The refusal that comes to its own end stays as it is."""
        name, own = 'FAILED: run B refused by name: ', 'FAILED: run B refused by name: waist law; label; during the hold: ' + LOSS
        for earlier, reason, want, kind in (((), 'FAILED: fall', 'FAILED: fall', 'rule'), ((LOSS,), 'FAILED: fall', name + LOSS + '; ended by: FAILED: fall', 'error'), ((LOSS,), name + LOSS, name + LOSS, 'rule'),
                                            (('waist law', LOSS), 'FAILED: fall', name + 'waist law; then: ' + LOSS + '; ended by: FAILED: fall', 'error'), (('waist law', LOSS), own, own, 'rule'), (('waist law', LOSS), name + LOSS, name + 'waist law; then: ' + LOSS + '; ended by: ' + name + LOSS, 'error')):
            with self.subTest(want): live = NS(end_kind='rule'); c = IC.Continuation.__new__(IC.Continuation); c.__dict__.update(log_file=None, ins_pool=None, insert=dict(run_b=live), log=lambda *a: None, earlier=earlier); c._finish(reason); self.assertEqual((c.reason, c.state, live.end_kind), (want, 'done', kind))

    def test_order_of_two_refusals_in_the_carry(self):
        """Carry._watch_grip and Carry._no_take_over with the real driver: run B was refused from outside before the take-over (as by the waist law), the loss follows in the walk. Both are named, the first one first, whoever ends the run."""
        for first in ('', 'planted: waist law'):
            for fall in (False, True):
                with self.subTest(first=first, fall=fall):
                    with self.short(): r = TL.Rig()
                    c = IC.Continuation.__new__(IC.Continuation); c.__dict__.update(log_file=None, ins_pool=None, insert=dict(run_b=r.live), log=lambda *a: None, state='wait'); stops = []
                    if first: r.live.refuse_from_outside(first)
                    ca = CA.Carry.__new__(CA.Carry); ca.__dict__.update(_cont=c, phase='walk', t_hold=0., target=None, events=[], nav=NS(act=('stand', 0, 5.), stop_after_leg=lambda: stops.append(1)), grip_watch=NS(tick=lambda *a: True, reason=LOSS, loss=True, t=1.))
                    ca._watch_grip(NS(t=1., joints=None)); self.assertEqual((c.earlier, stops), (((first,) if first else ()) + (LOSS,), [1])); self.assertEqual(r.live.conn.reason, first or LOSS)
                    if fall: c.fail('FAILED: fall')
                    else: [ca._no_take_over(NS(t=t), False) for t in (1., 3.999)]; self.assertEqual(c.state, 'wait'); ca._no_take_over(NS(t=4.), False)
                    self.assertEqual((c.state, c.reason), ('done', 'FAILED: run B refused by name: ' + '; then: '.join(c.earlier) + ('; ended by: FAILED: fall' if fall else '')))

    def test_registration_and_log_name_the_watch(self):
        """Not named: off, in the registration and in the log. A run with the watch and a registration without it, or the other way round, differ by name; so does a record of the watch that never looked."""
        good = {k: v for k, v in TL.Start.GOOD.items() if k in RL.REGISTERED}; base = RL.settings_of(dict(TL.Start.GOOD, TRIM_RUN_B_CPUS='0-3')); self.assertIs(base['grip_watch'], False)
        lines = ['%s=%s' % kv for kv in good.items()] + ['TRIM_RUN_B_MOVED_PART_MM=1.0', 'TRIM_RUN_B_RACK_CHECK=log', 'TRIM_RUN_B_GOAL_BODY=1', 'TRIM_RUN_B_STOP_LIFT_MM=6', 'TRIM_WAIST_LAW=diff', 'TRIM_RUN_B_REST_HEIGHT=legs', 'TRIM_RUN_B_REST_STILL=1', 'TRIM_RUN_B_CPUS=0-3,8', 'TRIM_RUN_B_CAP_S=85', 'TRIM_RUN_B_LATE=refuse']
        text = lambda *more: '\n'.join((RL.SETTINGS_BLOCK[0], *lines, *more, RL.SETTINGS_BLOCK[1])) + '\n'
        named = {x: RL.registered(text(*(['%s=%s' % (GW.SWITCH, x)] if x else []))) for x in ('', '0', '1')}; self.assertEqual([named[x]['grip_watch'] for x in ('', '0', '1')], [False, False, True]); self.assertEqual(named[''], named['0'])
        with self.assertRaisesRegex(ValueError, 'is not NAME=value of a setting'): RL.registered(text(GW.SWITCH + '=on'))
        self.assertEqual(RL.differences(named[''], dict(named[''], grip_watch=GW.watch_logged(dict(grip_watch=dict(ticks=5))))), 'grip_watch: log True, registration False')
        self.assertEqual(RL.differences(named['1'], dict(named['1'], grip_watch=GW.watch_logged({}))), 'grip_watch: log False, registration True')
        for bad in (None, {}, dict(ticks=0), dict(ticks=None), dict(ticks=True), True, 0):
            with self.subTest(bad): got = GW.watch_logged(dict(grip_watch=bad)); self.assertIsInstance(got, str); self.assertNotIn(got, (named['']['grip_watch'], named['1']['grip_watch']))


class Walk(unittest.TestCase):
    """The real plan of the walk (nobackup_legs) through the real Mission._advance; the skill is a stand-in whose legs take 1 s and whose trim bursts take .4 s."""

    def walk(self, loss=None, r0=.6, ok=True):
        did, status = [], {}
        class Skill:
            mode, result, p, yaw_u, network, cont_n, height, quat = 'stand', None, np.array([-r0, 0., 0.]), 0., NS(heading_hold=None), 0, .78, None
            def go(s, kind, secs): did.append(kind); s.mode, s.kind, s.end = 'walk', kind, m.ms + int(1000 * secs)
            def lat_hold(s, *a): s.go('lat_hold', 1.)
            def range_move(s, sign, secs, floor, **k): s.go('range_move', .4); s.p[0] += .05 * sign
        k = Skill(); m = CA.TransferMission.__new__(CA.TransferMission); m.__dict__.update(skill=k, plan=CA.nobackup_legs([-.4, -.4], 5., -.1, .2, .4, last_stand=5.), act=None, results=[], stage='stand_test', ms=0, last_stand_s=5., events=[], turn_timeout_accept=False, vis_to_active=False)
        m._event = lambda x: x; gate = None
        with mock.patch.multiple(NAV, TRIM=True, CONTINUE=False, STAND_HEAD0=False, WALK_HEAD0=False):
            while m.stage == 'stand_test' and m.ms < 40000:
                if k.mode == 'walk' and m.ms >= k.end: k.mode, k.result = 'done', dict(kind=k.kind, ok=ok or k.kind != 'lat_hold', reason='time', yaw_rad=0., forward_m=0., lateral_m=-.4, duration_s=1.)
                if loss is not None and m.ms == loss: m.stop_after_leg()
                m._advance(status, np.zeros(43)); m.ms += 20
                if gate is None and CA.leg_done_gate(m.results, m.plan, m.act, m.stage): gate = m.ms
        return did, gate, m.ms, m

    def test_no_further_leg_after_a_loss(self):
        """Control: both legs and a trim. With a loss: what moves is finished, nothing moves after it, the stand is the long last one and starts with the end of the movement (or goes on), and the feet gate opens when a leg was finished."""
        did, gate, end, _ = self.walk(); self.assertEqual(did[:3], ['lat_hold', 'lat_hold', 'range_move']); full = did
        starts = dict(stand1=1000, leg1=2500, stand2=4000, leg2=5600, rest=6700)
        for name, n in (('stand1', 0), ('leg1', 1), ('stand2', 1), ('leg2', 2), ('rest', 2)):
            with self.subTest(name):
                did, gate, end, m = self.walk(starts[name]); self.assertEqual(did, full[:n]); self.assertEqual(gate is not None, n > 0); stand = {'stand1': 0, 'leg1': 3000, 'stand2': 3000, 'leg2': 6000, 'rest': 6000}[name]; self.assertAlmostEqual(end, stand + 5000, delta=140)
        burst = next(t for t in range(6500, 12000, 20) if self.walk(t)[0] == full[:3]); did, gate, end, _ = self.walk(burst); self.assertEqual(did, full[:3]); self.assertIsNotNone(gate)
        self.assertEqual(self.walk(2500, ok=False)[0], ['lat_hold'])                         # a leg that failed ends the walk as before


if __name__ == '__main__':
    unittest.main()
