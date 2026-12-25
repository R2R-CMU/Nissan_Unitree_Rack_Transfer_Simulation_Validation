"""Fault cases of the leg load at the gate (TRIM_LEG_LOAD=1): a value that is no measurement must never look like one, and the program's own y must never take its place. Needs TRIM_ROOT (robot model)."""
import os, unittest
from types import SimpleNamespace as NS
from unittest import mock
import numpy as np
import mujoco as mj
from . import carry as CA, locomotion as LO, rest_feet as RF, run_b_live as RL, run_b_rest as RR
from .legload import LOW_ROW, LegLoad, RING

UP, PROGRAM = np.array([1., 0., 0., 0.]), np.array([-.455, .0735])      # y of the program in the recorded walk from S13; the stand was accepted at -0.022
TAU = np.zeros(43); TAU[:12] = [-2.4, -.43, .21, -16.71, -.15, 0., -3.05, .32, -.16, -11.39, -.15, 0.]      # stands on the bent legs of Q with 200 N left and 140 N right
Q = np.zeros(43); Q[[0, 6]], Q[[3, 9]], Q[[4, 10]] = -.3, .6, -.3      # hips, knees, ankles (pitch)


@unittest.skipUnless(os.environ.get('TRIM_ROOT'), 'needs TRIM_ROOT (robot model)')
class Gate(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = mj.MjModel.from_xml_path(os.path.join(os.environ['TRIM_ROOT'], 'approach.xml'))

    def setUp(self):
        for p in (mock.patch.dict(os.environ, {'TRIM_LEG_LOAD': '1'}), mock.patch.object(LO, 'LEG_LOAD_ON', True), mock.patch.object(LO, 'LegLoad', LegLoad, create=True), mock.patch.object(RF, 'DEST_FIT_IMU_YAW', True)):
            p.start(); self.addCleanup(p.stop)
        self.new()

    def new(self):
        s, m = object.__new__(LO.LocoSkill), self.m; self.s = s; s.m, s.kin, s.data = m, mj.MjData(m), NS(qpos=np.zeros(50), qvel=np.zeros(49))
        s.feet = np.array([m.body(k + '_ankle_roll_link').id for k in ('left', 'right')]); s.soles = np.isin(m.geom_bodyid, s.feet) & (m.geom_type == mj.mjtGeom.mjGEOM_SPHERE)
        s.quat, s.p, s.stance, s.anchor, s.height, s._leg_written, s.leg_load = UP.copy(), PROGRAM.copy(), None, None, 0., None, LegLoad(m)
        self.c = NS(gate_open=None)

    def push(self, n=RING, cmd=TAU):
        for _ in range(n): self.s.leg_load.ring_push(cmd)

    def good(self): self.push(); self.s._odometry(Q)

    def walk(self):
        """The normal start: the first block comes before any command (refused, 1 is normal), then three good ones; the leg load is then set apart from the program as in the recorded walk."""
        self.new(); self.s._odometry(Q)
        for _ in range(3): self.good()
        self.s.leg_load.p = np.array([-.4, -.0218])

    def gate(self): return CA.gate_position(NS(skill=self.s), self.c, self.s.p)

    def refused(self, words):
        pos, more = self.gate(); self.assertIsNone(pos); self.assertIn(words, more['odometry_note']); self.assertEqual(more['program_xy'], self.s.p.tolist())

    def test_a_good_walk_gives_x_of_the_program_and_y_of_the_leg_load(self):
        self.walk(); pos, more = self.gate(); lg = self.s.leg_load
        np.testing.assert_allclose(lg.rows[-1]['fz'], [200, 140], atol=.1); self.assertEqual(pos, [float(self.s.p[0]), -.0218]); self.assertEqual(more['odometry_note'], ''); self.assertEqual((lg.refused, lg.no_load, lg.dropped, len(lg.rows)), (1, 0, 0, 3))

    def test_switch_off_passes_the_program_on(self):
        with mock.patch.dict(os.environ, {'TRIM_LEG_LOAD': '0'}): pos, more = self.gate()
        self.assertIs(pos, self.s.p); self.assertEqual(more, {})

    def test_no_object_and_no_walking_program(self):
        self.s.leg_load = None; self.refused('no leg-load object')
        pos, more = CA.gate_position(NS(skill=None), self.c, None); self.assertIsNone(pos); self.assertIn('no walking program', more['odometry_note'])

    def test_short_ring(self):
        for _ in range(5): self.s._odometry(Q); self.push(3)      # 15 commands at the most, one block needs 20
        self.assertEqual(self.s.leg_load.p.tolist(), self.s.p.tolist())      # the silent case of before: the leg load holds the position of the program
        self.refused('no block was calculated (5 refused)')

    def test_last_block_refused(self):
        self.walk(); self.s.leg_load.update(UP, np.full(43, np.nan), TAU[:12]); self.refused('2 blocks refused, normal is 1')

    def test_one_more_refused_block_than_normal(self):
        for bad in (dict(q43_last=np.full(43, np.nan)), dict(quat=UP * np.nan), dict(quat=UP * 0.), dict(quat=UP * 1.1), dict(tau12_block=np.full(12, np.inf)), dict(tau12_block=None)):
            self.walk(); self.s.leg_load.update(**{**dict(quat=UP, q43_last=Q, tau12_block=TAU[:12]), **bad}); self.good(); self.refused('2 blocks refused, normal is 1')

    def test_a_walk_that_starts_with_a_full_ring_has_no_normal_refused_block(self):
        """The one allowed refused block is the one before the first good one. Counted alone, one bad block in the middle of a walk that started with a full ring would pass."""
        for bad, words in ((None, ''), (dict(quat=UP * 1.1), '1 blocks refused after the first calculated one, normal is 0'), (dict(tau12_block=None), '1 blocks refused after the first calculated one, normal is 0')):
            self.new()
            for _ in range(3): self.good()
            if bad is not None: self.s.leg_load.update(**{**dict(quat=UP, q43_last=Q, tau12_block=TAU[:12]), **bad}); self.good()
            lg = self.s.leg_load; self.assertEqual((lg.refused, lg.refused_later), (0, 0) if bad is None else (1, 1))
            if bad is None: self.assertIsNotNone(self.gate()[0])
            else: self.refused(words)
        self.walk(); self.assertEqual((lg.refused, self.s.leg_load.refused, self.s.leg_load.refused_later), (1, 1, 0)); self.assertIsNotNone(self.gate()[0])      # the normal start

    def test_command_that_is_not_usable(self):
        for bad in (TAU * np.nan, TAU[:42]): self.walk(); self.push(1, bad); self.good(); self.refused('1 commands not usable')

    def test_impossible_load(self):
        """Not finite, below 0 on both feet, too small or too large: the block is refused, counted and visible, and the position does not move; before, the left foot was taken with load 0."""
        lift = Q.copy(); lift[[0, 3]] = -.8, 1.2      # the left foot swings
        for w, ok in ((np.nan, False), (-1., False), (49., False), (51., True), (999., True), (1001., False), (6e11, False)):
            with self.subTest(load=w):
                self.walk(); lg = self.s.leg_load; before = lg.p.copy(); self.push()
                with mock.patch.object(np.linalg, 'solve', lambda A, b: np.full(6, w)): lg.update(UP, lift, lg.block_torque())
                self.assertEqual((lg.no_load, lg.bad_load), (0, 0) if ok else (1, 0 if w < 50. else 1))
                if ok: self.assertGreater(np.abs(lg.p - before).max(), .01); continue
                words = 'both feet below 50 N in 1 blocks, normal is 0' if w < 50. else '1 blocks with a load that is not finite or above 1000 N, normal is 0'; np.testing.assert_array_equal(lg.p, before); self.refused(words); self.good(); self.refused(words)

    def test_one_foot_not_finite(self):
        """The other foot has a good load; which one stands is not known all the same."""
        for bad in (0, 1):
            with self.subTest(foot=bad):
                self.walk(); lg = self.s.leg_load; self.push(); loads = iter([np.nan, 200.] if bad == 0 else [200., np.nan])
                with mock.patch.object(np.linalg, 'solve', lambda A, b: np.full(6, next(loads))): lg.update(UP, Q, lg.block_torque())
                self.assertEqual((lg.no_load, lg.bad_load), (1, 1)); self.refused('1 blocks with a load that is not finite')

    def test_flight_phase(self):
        """Both feet below 50 N for 1, 3 or 50 blocks (20 ms to 1 s) in the middle of the walk: not one is allowed. The position stands still meanwhile, and good blocks or a new absolute position of the program afterwards do not make it valid again."""
        long = 'too little load on both feet in 50 blocks in a row, a flight phase has at most 10: wrong data'
        for n in (1, 3, 50):
            with self.subTest(blocks=n):
                self.walk(); lg = self.s.leg_load; before = lg.p.copy()
                with mock.patch.object(np.linalg, 'solve', lambda A, b: np.full(6, 30.)):
                    for _ in range(n): self.push(); lg.update(UP, Q, lg.block_torque())
                words = long if n == 50 else 'both feet below 50 N in %d blocks, normal is 0' % n; np.testing.assert_array_equal(lg.p, before); self.refused(words)
                for _ in range(20): self.good()
                self.refused(words); self.s.p = np.array([-.45, .03]); self.s.anchor = None
                for _ in range(3): self.good()
                self.assertAlmostEqual(lg.p[1], .03, places=9); self.refused(words)

    def test_a_gap_is_spanned_from_the_last_good_block(self):
        """The same foot stands and the body moves during a refused block: the next good block has the whole motion, nothing is lost."""
        end = Q.copy(); end[[0, 6]] = -.25; got = {}; solve = np.linalg.solve
        for gap in ('none', 'attitude', 'load'):
            self.walk(); lg = self.s.leg_load
            for k in range(1, 4):
                bad = k == 2; self.push()
                with mock.patch.object(np.linalg, 'solve', (lambda A, b: np.full(6, 30.)) if bad and gap == 'load' else solve): lg.update(UP * (np.nan if bad and gap == 'attitude' else 1.), Q + (end - Q) * k / 3, lg.block_torque())
            got[gap] = lg.p.copy()
        for gap in ('attitude', 'load'): np.testing.assert_allclose(got[gap], got['none'], atol=1e-12)
        self.assertGreater(np.abs(got['none'] - [-.4, -.0218]).max(), .005)

    def test_old_commands_are_not_used_again(self):
        """A full ring is not enough: every block needs 20 new good commands."""
        for new in (0, 19):
            with self.subTest(new=new): self.walk(); self.push(new); self.s._odometry(Q); self.assertEqual(self.s.leg_load.refused, 2); self.refused('2 blocks refused, normal is 1'); self.good(); self.refused('2 blocks refused, normal is 1')

    def test_position_of_the_program_not_finite_and_then_good_again(self):
        self.walk(); self.s.p[1] = np.nan; self.s.anchor = None; self.good(); self.assertIsNone(self.gate()[0]); self.assertIn('not finite', self.gate()[1]['odometry_note'])
        self.s.p = np.array([-.45, .03]); self.s.anchor = None; self.good(); self.good(); self.assertAlmostEqual(self.gate()[0][1], .03, places=9)

    def test_position_not_finite(self):
        self.walk(); self.s.leg_load.p[1] = np.nan; self.refused('not finite')

    def test_after_the_gate_the_leg_load_keeps_the_value_of_the_gate(self):
        """The program goes on writing its own position; the leg load must not copy it, or a record made later would show the program's y as leg load."""
        self.walk(); y = self.gate()[0][1]; self.c.gate_open = 30.; self.gate(); self.s.p[1] += .05; self.s.anchor = None
        for _ in range(3): self.good()
        self.assertEqual((self.s.leg_load.p[1], y), (-.0218, -.0218)); self.refused('stopped at the gate')

    def test_the_leg_load_stops_after_the_gate(self):
        self.walk(); self.assertIsNotNone(self.gate()[0]); self.c.gate_open = 30.; self.refused('stopped at the gate')
        n = len(self.s.leg_load.rows); self.good(); self.assertEqual(len(self.s.leg_load.rows), n)

    def test_the_program_walks_the_same_with_and_without_the_leg_load(self):
        rng = np.random.default_rng(1); joints = Q + .05 * rng.standard_normal((12, 43)); seen = []
        for on in (True, False):
            self.new()
            with mock.patch.object(LO, 'LEG_LOAD_ON', on):
                for k, q in enumerate(joints):
                    if k == 6: self.s.p[1] += .03; self.s.anchor = None      # the navigation writes a position from its picture
                    self.s._odometry(q); seen.append(self.s.p.copy()); self.push()
        np.testing.assert_array_equal(seen[:12], seen[12:]); self.assertGreater(np.ptp(np.array(seen)[:12, 1]), .01)

    def test_the_gate_names_the_reason_and_logs_both_y(self):
        for good in (True, False):
            self.new(); lines = []; c = NS(log=lines.append, t0=None, hold_s=None, wrist_req_done=True); hook = RR.make_rest_hook(c, os.environ['TRIM_ROOT'])
            if good: self.walk()
            pos, more = self.gate(); feed = dict(imu=UP, gyro=np.zeros(3), odometry_xy=pos, **more); self.assertLessEqual(set(feed), set(RL.FEED)); hook(30., Q, True, 'hold', feed)
            if good: self.assertEqual(hook.state(), 'feeding', lines); self.assertEqual(c.gate_open, 30.); self.assertTrue(any('y -0.0218 m from the leg load' in x and 'y 0.0735' in x for x in lines), lines)
            else: self.assertEqual((hook.state(), hook.why()), ('start_failed', 'leg load: ' + self.s.leg_load.unusable())); self.assertIn('no block was calculated', hook.why()); self.assertFalse(hasattr(c, 'gate_open')); self.assertTrue(any('start refused: leg load: no block' in x for x in lines), lines); n = len(lines); hook(30.001, Q, True, 'hold', dict(feed, odometry_xy=[-.45, -.02])); self.assertEqual((hook.state(), len(lines)), ('start_failed', n))      # final: a later position does not start it again
        for feed, words in ((dict(imu=None, odometry_xy=None, odometry_note='x'), 'attitude missing at the gate'), (dict(imu=UP, odometry_xy=None), 'odometry missing at the gate')):      # these stay errors
            c = NS(log=lines.append, t0=None, hold_s=None, wrist_req_done=True); hook = RR.make_rest_hook(c, os.environ['TRIM_ROOT']); hook(30., Q, True, 'hold', dict(feed, gyro=np.zeros(3))); self.assertEqual((hook.state(), hook.why()), ('start_failed', words))


    def ending(self, nav=None):
        """What the real gate and the real rest hook make of the state of the leg load."""
        lines = []; c = NS(log=lines.append, t0=None, hold_s=None, wrist_req_done=True); hook = RR.make_rest_hook(c, os.environ['TRIM_ROOT'])
        pos, more = self.gate() if nav is None else CA.gate_position(nav, self.c, None); hook(30., Q, True, 'hold', dict(imu=UP, gyro=np.zeros(3), odometry_xy=pos, **more)); end = hook.state(), hook.why()
        if pos is None: hook(30.001, Q, True, 'hold', dict(imu=UP, gyro=np.zeros(3), odometry_xy=[-.45, -.02], odometry_note='')); self.assertEqual((hook.state(), hook.why()), end)      # final: a later position does not start it again
        return end

    def load(self, *newton):
        for w in newton:
            self.push()
            with mock.patch.object(np.linalg, 'solve', lambda A, b: np.full(6, w)): self.s.leg_load.update(UP, Q, self.s.leg_load.block_torque())

    def test_only_too_little_load_is_a_rule(self):
        """Every other reason is an error of the program or of the data and must not end the run as a rule that worked, also together with too little load."""
        L = lambda: self.s.leg_load
        errors = dict(object_missing=lambda: setattr(self.s, 'leg_load', None), no_new_command=lambda: self.s._odometry(Q), one_command_too_few=lambda: (self.push(19), self.s._odometry(Q)), command_not_finite=lambda: (self.push(1, TAU * np.nan), self.good()),
                      command_with_42_values=lambda: (self.push(1, TAU[:42]), self.good()), joints_not_finite=lambda: (self.push(), L().update(UP, Q * np.nan, L().block_torque())), attitude_of_zeros=lambda: (self.push(), L().update(UP * 0., Q, L().block_torque())),
                      position_not_finite=lambda: L().p.__setitem__(1, np.nan), load_above_1000=lambda: self.load(1001.), load_not_finite=lambda: self.load(np.nan), read_a_second_time=lambda: setattr(self.c, 'gate_open', 30.))
        for name, fault in errors.items():
            for low in (0, 1, 2):      # without, before and after a block with too little load
                with self.subTest(name, low=low):
                    self.walk()
                    if low == 1: self.load(30.)
                    fault()
                    if low == 2 and self.s.leg_load is not None: self.load(30.)
                    state, why = self.ending(); self.assertEqual(state, 'start_failed', why); self.assertTrue(why.startswith('leg load: '), why); self.assertNotIn('both feet', why)
        self.new()
        for _ in range(5): self.s._odometry(Q)      # the commands never reach the leg load
        self.assertEqual(self.ending(), ('start_failed', 'leg load: no block was calculated (5 refused)')); self.assertEqual(self.ending(NS(skill=None)), ('start_failed', 'leg load: no walking program'))
        for start in (self.walk, self.new):         # too little load after a good start, and from the first block on
            start(); self.load(30., 49., 0.); self.assertEqual(self.ending(), ('no_leg_load', 'both feet below 50 N in 3 blocks, normal is 0'))
        self.new(); self.load(30.); self.s._odometry(Q); self.good(); self.assertEqual(self.ending(), ('start_failed', 'leg load: 1 blocks refused after the first calculated one, normal is 0'))
        self.walk(); self.assertEqual(self.ending(), ('feeding', ''))


    def test_too_little_load_for_a_long_time_is_an_error(self):
        """A real flight phase is short. Counted is the longest row of blocks without a good one between them, over the whole walk and from the first block on."""
        for n, state in ((LOW_ROW, 'no_leg_load'), (LOW_ROW + 1, 'start_failed')):
            for start in (self.walk, self.new):
                for after in (0, 3):      # good blocks afterwards change nothing
                    with self.subTest(n=n, start=start.__name__, after=after):
                        start(); self.load(*[30.] * n); [self.good() for _ in range(after)]; got = self.ending(); self.assertEqual(got[0], state, got[1]); self.assertIn('%d blocks' % n, got[1])
        self.walk()
        for _ in range(4): self.load(*[30.] * LOW_ROW); self.good()
        self.assertEqual(self.ending(), ('no_leg_load', 'both feet below 50 N in %d blocks, normal is 0' % (4 * LOW_ROW)))      # four short phases stay a rule

    def test_wrong_data_of_a_whole_walk_is_an_error(self):
        """Finite but wrong torques or joints give loads of a few newtons for a long time. This must not look like a rule that worked."""
        for name, cmd, q in (('torques of zero', TAU * 0., Q), ('torques too small by 1000', TAU / 1000., Q), ('wrong sign', -TAU, Q)):
            with self.subTest(name):
                self.new(); self.s._odometry(q)
                for _ in range(40): self.push(RING, cmd); self.s._odometry(q)
                state, why = self.ending(); self.assertEqual(state, 'start_failed', why); self.assertIn('wrong data', why)


if __name__ == '__main__':
    unittest.main()
