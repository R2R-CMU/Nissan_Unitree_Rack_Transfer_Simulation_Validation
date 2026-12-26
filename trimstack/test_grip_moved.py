"""Movement of the part in the hand (grip_moved.py, only printed). No simulation step. Needs TRIM_ROOT. The numbers of a real run are checked by a program of its own, not here.
Run: python -B -m trimstack.test_grip_moved"""
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from . import grip_moved as GM, insert_cont as IC, run_b_live as RL, test_run_b_live as TL
from .test_run_b_live import DOWN, Rig

LINKS = ['right_hand_thumb_2_link', 'right_hand_middle_1_link', 'right_hand_index_1_link']


def pose(xyz_mm, turn_deg=(0., 0., 0.)):
    W = np.eye(4); W[:3, :3] = Rot.from_euler('xyz', turn_deg, degrees=True).as_matrix(); W[:3, 3] = 1e-3 * np.array(xyz_mm, float); return W


@unittest.skipIf(TL.MODEL is None, 'TRIM_ROOT unset')
class Measure(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from . import arm_fk, run_b_planner as RPL
        cls.sp = RPL._load_sp(); cls.m = GM.MovedInTheHand(cls.sp, cls.sp.Geometry(arm_fk.build_arm_model_from_design(os.environ['TRIM_ROOT']), LINKS)); cls.posture = {k: 0. for k in cls.m.geo.posture_joints}

    def test_way_of_the_farthest_corner(self):
        """Against an own calculation over all points of the part: a shift moves every corner alike, a turn moves the far ones most; the hull loses nothing."""
        P = self.m.geo.part_points(); r = np.random.default_rng(2)
        self.assertAlmostEqual(self.m.way_mm(self.m.corners, pose((0, 0, 0)), pose((3, 4, 0))), 5., places=9); self.assertLess(len(self.m.corners), len(P))
        for _ in range(20):
            a, b = (pose(r.normal(size=3) * 40, r.normal(size=3) * 30) for _ in range(2)); want = max(1e3 * np.linalg.norm((b @ np.r_[p, 1.] - a @ np.r_[p, 1.])[:3]) for p in P[r.choice(len(P), 40)]); have = self.m.way_mm(self.m.corners, a, b)
            self.assertGreaterEqual(have, want - 1e-9); self.assertAlmostEqual(have, 1e3 * np.linalg.norm((P @ (b[:3, :3] - a[:3, :3]).T + b[:3, 3] - a[:3, 3]), axis=1).max(), places=9)

    def test_distance_is_that_of_the_part_to_the_free_links(self):
        """The part far away from the hand, brought back along one line: the distance falls by the way until the shapes are near. Pairs inside the hand do not count (they would give one constant), nor do the three links that hold the part."""
        free = {self.m.name(g) for g in self.m.free_links}; self.assertFalse(free & set(LINKS)); self.assertTrue({'right_wrist_yaw_link', 'right_hand_thumb_0_link', 'right_hand_index_0_link', 'right_hand_middle_0_link'} <= free)
        far = [self.m.to_hand(pose((x, 0, 0)), self.posture)[0] for x in (2000., 1900., 1800.)]; self.assertTrue(80. < far[0] - far[1] <= 100.0001 and 80. < far[1] - far[2] <= 100.0001, far)
        inside = 1e3 * self.m.geo.dist(self.m.geo.hand, self.m.geo.hand, self.m.geo.in_hand[2][len(self.m.geo.part):])[0] if len(self.m.geo.in_hand) == 3 else None; print('free links', sorted(free), '| pairs inside the hand, not counted: %s mm' % inside)
        r = self.m(pose((2000, 0, 0)), self.posture, pose((2003, 4, 0))); self.assertAlmostEqual(r['moved_mm'], 5., places=6); self.assertAlmostEqual(r['front_mm'], 5., places=6); self.assertAlmostEqual(r['turn_deg'], 0., places=6)
        self.assertAlmostEqual(r['limit_mm'], far[0] - self.sp.RULE_MM['hand_links'], places=6); self.assertAlmostEqual(self.m(pose((2000, 0, 0)), self.posture, pose((2000, 0, 0), (0, 0, 7.5)))['turn_deg'], 7.5, places=6)
        with self.assertRaises(ValueError): self.m(pose((2000, 0, 0)), self.posture, np.full((4, 4), np.nan))
        one, geo, nearer = lambda g: 1e3 * float(self.m.geo.dist(self.m.geo.part, [g])[0]), self.m.geo, 0      # the shapes stand as the call before has left them
        for x in range(0, 400, 50):
            for y in (-80, 0, 80):
                with self.subTest('part among the fingers', x=x, y=y):
                    room, link = self.m.to_hand(pose((x, y, 0)), self.posture); held = min(one(g) for g in geo.hand if self.m.name(g) in LINKS); self.assertAlmostEqual(room, min(map(one, self.m.free_links)), places=3); self.assertNotIn(link, LINKS); nearer += held < room - 1.
        self.assertGreater(nearer, 0)      # places where a link that holds the part is the nearest one: it must not count there

    def test_switch(self):
        late = dict(TRIM_RUN_B_LATE_PICTURE='1.2;35,6'); self.assertEqual([GM.moved_rule(e) for e in ({}, {GM.SWITCH: ''}, {GM.SWITCH: 'print'}, {GM.SWITCH: 'refuse', **late})], ['', '', 'print', 'refuse'])
        for e in ({GM.SWITCH: '1'}, {GM.SWITCH: 'refuse'}, {GM.SWITCH: 'refuse', 'TRIM_RUN_B_LATE_PICTURE': 'off'}):
            with self.subTest(e), self.assertRaises(ValueError): GM.moved_rule(e)


@unittest.skipIf(TL.MODEL is None, 'TRIM_ROOT unset')
class InTheRun(TL.Case):
    RULE, slots = TL.LatePicture.RULE, TL.LatePicture.slots
    def play(self, switch='', moved=None, late=True, no_hand=False, **kw):
        with self.slots():
            r = Rig(**({'picture': self.RULE} if late else {}), **kw); said = []; r.live.log = said.append
            if switch: r.live.p.update(moved_rule=switch, moved=moved or (lambda: self.stub()))
            if no_hand: real = r.live.p['posture']; r.live.p['posture'] = lambda q: 1 / 0 if sys._getframe(1).f_code.co_name == '_late_picture' else real(q)      # only the call for this number
            r.run()
        r.said, r.record = said, r.live.summary(); self.assertFalse([x for x in said if '(only printed' in x or '(setting refuse)' in x])      # the log of the run comes first and names only the setting
        with tempfile.TemporaryDirectory(dir=os.environ.get('TMPDIR')) as d: r.live.save_pictures(d); f = Path(d) / 'run_b_grip_moved.json'; r.moved = json.loads(f.read_text()) if f.exists() else None; self.assertTrue((Path(d) / 'run_b_pictures.npz').exists())
        return r

    @staticmethod
    def stub(room=12., less=5., error=None):
        class M:
            corners, less_mm = np.zeros((1, 3)), less
            way_mm = staticmethod(GM.MovedInTheHand.way_mm)
            def to_hand(self, W, posture):
                assert len(posture) > 20
                if error: raise error
                return room, 'right_hand_index_0_link'
            def __call__(self, a, posture, b): room_, link = self.to_hand(a, posture); return dict(moved_mm=self.way_mm(self.corners, a, b), limit_mm=room_ - less, part_to_hand_mm=room_, less_mm=less, link=link, front_mm=0., turn_deg=0.)
        return M()

    def alike(self, a, b):
        self.assertEqual((len(a.out), a.states, a.c.reason, len(a.live.jobs)), (len(b.out), b.states, b.c.reason, len(b.live.jobs)))
        for x, y in zip(a.out, b.out):
            for i in (1, 2, 4): self.assertTrue(x[i] is None and y[i] is None or np.array_equal(x[i], y[i]), (x[0], i))

    def test_print_changes_nothing_and_always_says_something(self):
        """Every torque, target and state as without the switch: with a value, with a value far above the limit, with an error in the calculation, without the finger joints, without the late picture, and when the run ends before leg 1."""
        off = self.play(); self.assertEqual(off.states, DOWN); self.assertNotIn('grip_moved', off.record); self.assertIsNone(off.moved)
        for name, moved, want in (('value', None, 'farthest corner 1.00 mm, limit 7.00 mm (part to hand 12.00 mm at right_hand_index_0_link, less 5.0)'), ('above the limit', lambda: self.stub(room=4.), 'limit -1.00 mm'), ('error', lambda: self.stub(error=RuntimeError('planted')), 'not measured: RuntimeError: planted'),
                                  ('no geometry', lambda: 1 / 0, 'not measured: ZeroDivisionError')):
            with self.subTest(name): r = self.play('print', moved); self.alike(off, r); line = [x for x in r.said if 'movement of the part in the turn' in x]; self.assertEqual(len(line), 1); self.assertIn(want, line[0]); self.assertIn('only printed', line[0]); self.assertEqual(r.record['grip_moved'], dict(setting='print')); self.assertEqual('not_measured' in r.moved, 'not measured' in want)
        r = self.play('print', late=False); self.alike(self.play(late=False), r); self.assertEqual(r.moved, dict(not_measured='no late picture before stage 1'))
        r = self.play('print', no_hand=True); self.alike(off, r); self.assertEqual(r.moved, dict(not_measured='finger joints of the late picture: ZeroDivisionError: division by zero'))
        r = self.play('print', change=dict(plan=ValueError('planted plan'))); self.assertIn('not_measured', r.moved); self.assertIn('planted plan', r.c.reason)

    def test_refuse_ends_before_leg_1(self):
        """The switch that nobody has set yet: below the limit the run goes on, above it it ends by name before leg 1, as a rule, and with an error in the calculation as an error of the program, without a further picture."""
        r = self.play('refuse'); self.assertEqual(r.states, DOWN); self.assertEqual(r.record['grip_moved'], dict(setting='refuse')); self.assertNotIn('only printed', ' '.join(r.said))
        r = self.play('refuse', no_hand=True); self.assertEqual(r.states, DOWN[:3] + ['refused']); self.assertIn('movement of the part in the turn not measured: finger joints of the late picture: ZeroDivisionError', r.c.reason); self.assertEqual(r.live.end_kind, 'error')
        r = self.play('refuse', late=False); self.assertEqual(r.states, DOWN[:3] + ['refused']); self.assertIn('movement of the part in the turn not measured: no late picture', r.c.reason); self.assertEqual(r.live.end_kind, 'rule')
        for moved, kind, want in ((lambda: self.stub(room=5.5), 'rule', 'movement of the part in the turn: farthest corner 1.00 mm, limit 0.50 mm (part to hand 5.50 mm at right_hand_index_0_link, less 5.0); leg 1 not started'), (lambda: self.stub(error=RuntimeError('planted')), 'error', 'movement of the part in the turn not measured: RuntimeError: planted'), (lambda: self.stub(error=RL.Late('planted, too late')), 'rule', 'movement of the part in the turn not measured: planted, too late')):
            with self.subTest(want): r = self.play('refuse', moved); self.assertEqual(r.states, DOWN[:3] + ['refused']); self.assertTrue(r.c.reason.startswith('FAILED: run B refused by name: ' + want), r.c.reason); self.assertEqual(r.live.end_kind, kind); self.assertEqual(len(r.wrist_calls), 2)

    def test_the_log_is_on_the_disk_before_the_number(self):
        """The real end of the continuation with the real driver: also when the process is ended inside of this calculation, the log is there, whole, with the setting."""
        class Killed(BaseException): pass
        def killed(): raise Killed()
        with self.slots(): r = Rig(picture=self.RULE); r.live.p.update(moved_rule='print', moved=killed); r.run()
        with tempfile.TemporaryDirectory(dir=os.environ.get('TMPDIR')) as d:
            c = IC.Continuation.__new__(IC.Continuation); c.__dict__.update(log_file=str(Path(d) / 'insert_log.json'), ins_pool=None, insert=dict(run_b=r.live, arm_delay_s=0., cap_s=1., seated_hold_s=1.), log=lambda *a: None, state='x', path_file=None, first_step=None, rows=[], bal=None, move_state=None, move_reason='', move_log=[])
            with mock.patch.object(IC, 'balance_record', lambda c: {}), self.assertRaises(Killed): c._finish('planted end')
            log = json.loads((Path(d) / 'insert_log.json').read_text()); self.assertEqual((log['reason'], log['run_b']['grip_moved']), ('planted end', dict(setting='print'))); self.assertGreater(len(log['run_b']['played']), 0); self.assertTrue((Path(d) / 'run_b_pictures.npz').exists())      # and the hand pictures, too

    def test_registration_and_log_name_the_setting(self):
        """Not named: off. The log of a run and its registration differ by name when only one of them names it."""
        good = dict(TL.Start.GOOD, TRIM_RUN_B_CPUS='0-3'); self.assertEqual(RL.settings_of(good)['grip_moved'], ''); self.assertIn(RL.LATE_PICTURE, good)
        self.assertEqual([RL.settings_of(dict(good, **{GM.SWITCH: x}))['grip_moved'] for x in ('print', 'refuse')], ['print', 'refuse'])
        with self.slots(): r = Rig(picture=self.RULE).run()
        for setting, want in (('', ''), ('print', 'print'), ('refuse', 'refuse')): r.live.p['moved_rule'] = setting; self.assertEqual(RL.logged(json.loads(json.dumps(r.live.summary(), default=float)))['grip_moved'], want)
        live = json.loads(json.dumps(r.live.summary(), default=float))
        for bad in (None, {}, dict(setting=None), 0): self.assertNotIn(RL.logged(dict(live, grip_moved=bad))['grip_moved'], ('', 'print', 'refuse'))


if __name__ == '__main__':
    unittest.main()
