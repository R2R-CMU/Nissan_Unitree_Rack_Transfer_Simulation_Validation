"""Own place at rest: height window of the edge points (TRIM_REST_EDGE_WINDOW), whose y reaches the guard, planted gross errors, and one recorded walk through the real gate.
Needs TRIM_ROOT (drawing); class RecordedWalk needs REST_EDGE_WALK, too: the recorded walk of WALK_RECORD below, a transit run with TRIM_RUN_B=rest whose own rest fit was refused (bus.npz, insert_inputs.npz, transit_legs.json, carry/, and its text output beside the folder).
No simulation step, no true places: every number of the walk comes from what the robot itself had. Run: python -B -m unittest trimstack.test_rest_edge_window"""
import ast, json, os, re, subprocess, sys, textwrap, types, unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import mock
import numpy as np
import mujoco as mj
from . import carry as CA, insert_cont as IC, launch_check as LC, locomotion as LO, navigation as NA, rest_feet as RF, rest_pose as RP, run_b_rest as RR, test_legload_gate as LG, test_rest_feet as TF
from .legload import LegLoad
from .vision import intrinsics

ROOT, WALK = os.environ.get('TRIM_ROOT'), os.environ.get('REST_EDGE_WALK')
SWITCH = 'TRIM_REST_EDGE_WINDOW'
PITCH_M, GAP_M = .141, .300      # one slot to the side; the empty band between the two racks
UP = np.array([1., 0., 0., 0.])
window = lambda v: mock.patch.object(RP, 'EDGE_WINDOW', v)


class Switch(unittest.TestCase):
    def test_words(self):
        self.assertEqual([RP.edge_window(e) for e in ({}, {SWITCH: 'floor'}, {SWITCH: 'pelvis'})], ['floor', 'floor', 'pelvis'])
        for bad in ('', '0', '1', 'Pelvis', ' pelvis', 'pelvis ', 'off', 'none'):
            with self.subTest(bad), self.assertRaisesRegex(ValueError, SWITCH): RP.edge_window({SWITCH: bad})

    def test_read_from_the_environment_of_the_process(self):
        """In a process of its own, through the module that the rest hook loads before the walk."""
        env = {k: v for k, v in os.environ.items() if k != SWITCH}
        for set_, want in (({}, 'floor'), ({SWITCH: 'pelvis'}, 'pelvis'), ({SWITCH: 'on'}, None)):
            r = subprocess.run([sys.executable, '-B', '-c', 'from trimstack import run_b_rest; print(run_b_rest.RF.RP.EDGE_WINDOW)'], capture_output=True, text=True, cwd=str(Path(RF.__file__).resolve().parents[1]), env=dict(env, **set_))
            with self.subTest(set_):
                if want is None: self.assertNotEqual(r.returncode, 0); self.assertIn('%s must be unset, floor or pelvis' % SWITCH, r.stderr)
                else: self.assertEqual((r.returncode, r.stdout.strip()), (0, want), r.stderr[-500:])

    def test_dry_launch_check(self):
        rule = lambda env: [x for x in LC.check(dict(env, TRIM_RUN_B='rest', TRIM_DEST_FIT_IMU_YAW='1')) if 'run B switch' in x[1]]
        for env in ({}, {SWITCH: 'floor'}, {SWITCH: 'pelvis'}): self.assertEqual([x[0] for x in rule(env)], ['PASS'], env)
        self.assertEqual([(a, SWITCH in b) for a, b in rule({SWITCH: 'on'})], [('REFUSED', True)])


@unittest.skipUnless(ROOT, 'TRIM_ROOT needed')
class Edge(unittest.TestCase):
    """Made-up pictures at known places: rays against the drawing of the racks (test_rest_feet.PlantedArm)."""
    @classmethod
    def setUpClass(cls):
        TF.PlantedArm.setUpClass(); cls.p = TF.PlantedArm('ray_depth'); cls.x, cls.y = -.51, -.067; cls.depth = cls.p.ray_depth(cls.x, cls.y, hide=cls.p.right)

    def fit(self, word, depth=None, x=None):
        with window(word): return RF.transit_rest_fit(self.depth if depth is None else depth, np.zeros(43), UP, -(self.x if x is None else x), self.p.root, flag_yaw=True)

    def turned(self, x, y, yaw_deg):
        """(head picture 540 x 960, attitude) of the robot at this place, turned about the vertical, right arm left out."""
        m, d, a = self.p.m, mj.MjData(self.p.m), np.radians(yaw_deg) / 2; q = np.array([np.cos(a), 0., 0., np.sin(a)]); H, W = 270, 480; K = intrinsics((2 * H, 2 * W)).astype(float); K[:2] *= .5
        d.qpos[:3] = [x, y, RF.PLACE_BASE_Z]; d.qpos[3:7] = q; d.qpos[7:] = 0.; mj.mj_kinematics(m, d); mj.mj_camlight(m, d); d.geom_xpos[self.p.right] = [0, 0, -50]; c = d.cam('g1_head_rgb'); v, u = np.mgrid[0:H, 0:W]
        ray = np.stack([(u - K[0, 2]) / K[0, 0], (K[1, 2] - v) / K[1, 1], -np.ones_like(u, float)], -1).reshape(-1, 3); n = np.linalg.norm(ray, axis=1); hit, s = np.full(H * W, -1, np.int32), np.full(H * W, -1.)
        mj.mj_multiRay(m, d, c.xpos.copy(), ((ray / n[:, None]) @ c.xmat.reshape(3, 3).T).ravel(), None, 1, -1, hit, s, None, H * W, 10.); return RF.carry_to_full(np.where(s > 0, s / n, 0.).reshape(H, W).astype(np.float32)), q

    def test_the_fault_and_its_cure(self):
        """Close to the rack and turned, the shelf fronts in view below 0.47 m above the floor make a group of only 0.08, 0.05 and 0.02 m beside the gap at these three places (gap_edge asks for 0.10 m): no fit.
        With the new window it is 0.26, 0.22 and 0.18 m, and the known place comes out."""
        for y in (-.04, 0., .04):
            with self.subTest(y):
                picture, q = self.turned(-.42, y, 12.5); got = {}
                for word in RP.EDGE_WINDOWS:
                    with window(word): got[word] = RF.transit_rest_fit(picture, np.zeros(43), q, .42, self.p.root, flag_yaw=True)
                self.assertIsNone(got['floor']); np.testing.assert_allclose(got['pelvis'], (.42, 0., y), rtol=0, atol=.0005)

    def test_the_arm_in_front_is_cured_too(self):
        """The case of test_rest_feet.PlantedArm: the right arm in the picture spoils the sideways place by 0.33 m with the old window (there the guard refuses it); with the new window the known place comes out."""
        picture = self.p.ray_depth(self.x, self.y); a, b = [self.fit(word, picture) for word in ('floor', 'pelvis')]; self.assertEqual(a[:2], b[:2])
        self.assertGreater(abs(a[2] - self.y), .3); self.assertEqual(RF.odometry_guard(a[0], a[2], (self.x, self.y)), 'odometry_lateral'); self.assertLess(abs(b[2] - self.y), .0005); self.assertIsNone(RF.odometry_guard(b[0], b[2], (self.x, self.y)))

    def view_at_0(self, module):
        """rack_front_gap_k of this module without edge_base_z, on a view with the base at height 0."""
        m, d = self.p.m, mj.MjData(self.p.m); d.qpos[:3] = 0.; d.qpos[3:7] = UP; d.qpos[7:] = 0.; return module(m, d, self.depth, -self.x, 0.)

    def test_a_view_with_the_base_at_height_0_does_not_see_the_switch(self):
        """The final dock looks like this, and there the window is relative to the pelvis already. A caller that does not name edge_base_z gets the same numbers with the switch on and off, also when the program was loaded with
        the switch on, and they are those of navigation.rack_front_gap. (The views of the walk, the aisle and the carry have the base higher; they do not call this function.)"""
        want = self.view_at_0(NA.rack_front_gap); self.assertIsNotNone(want)
        for word in RP.EDGE_WINDOWS:
            with self.subTest(word), window(word): self.assertEqual([self.view_at_0(x.rack_front_gap_k) for x in (RF, rest_feet_with(word))], [want, want]); self.assertEqual(self.view_at_0(NA.rack_front_gap), want)
        planted = rest_feet_with('pelvis', ('K=None, edge_base_z=0.):', "K=None, edge_base_z=PLACE_BASE_Z if RP.EDGE_WINDOW == 'pelvis' else 0.):"))      # the default taken from the switch
        with window('pelvis'): self.assertIsNone(self.view_at_0(planted.rack_front_gap_k))      # such a view would get no fit at all
        for name in ('navigation', 'unloaded_dock', 'carry', 'char_mission'):      # and none of them asks for it
            text = (Path(RF.__file__).parent / (name + '.py')).read_text(); self.assertNotIn('EDGE_WINDOW', text, name); self.assertNotIn('edge_base_z', text, name)

    def test_only_the_sideways_place_changes(self):
        a, b = self.fit('floor'), self.fit('pelvis'); self.assertEqual(a[:2], b[:2])
        for f in (a, b): self.assertLess(abs(f[2] - self.y), .002)

    def handed_over(self, m, word):
        """Everything that transit_rest_fit of this module hands to rack_front_gap_k with this value of the switch."""
        real, seen = m.rack_front_gap_k, []

        def spy(model, d, depth, last_range, heading_bias, **k): seen.append(dict(k, model=id(model), view=d.qpos.tolist(), depth=depth.tobytes(), last_range=last_range, heading_bias=heading_bias, K=k['K'].tolist())); return real(model, d, depth, last_range, heading_bias, **k)
        front = m.rack_front_k

        def spy_front(model, d, depth, last_range, heading_bias, **k): seen[-1]['to rack_front_k'] = repr((id(model), d.qpos.tolist(), last_range, heading_bias, sorted((n, v.tolist() if isinstance(v, np.ndarray) else v) for n, v in k.items() if n != 'trace'))); return front(model, d, depth, last_range, heading_bias, **k)
        with window(word), mock.patch.object(m, 'rack_front_gap_k', spy), mock.patch.object(m, 'rack_front_k', spy_front): self.assertIsNotNone(m.transit_rest_fit(self.depth, np.zeros(43), UP, -self.x, self.p.root, model=self.p.m, flag_yaw=True))
        self.assertEqual(len(seen), 1); self.assertIn('to rack_front_k', seen[0]); return seen[0]

    def only_the_base_differs(self, m):
        a, b = self.handed_over(m, 'floor'), self.handed_over(m, 'pelvis'); self.assertEqual((a.pop('edge_base_z'), b.pop('edge_base_z')), (0., RF.PLACE_BASE_Z)); self.assertEqual((a['heading_bias'], a['last_range']), (0., -self.x))
        self.assertEqual([k for k in a if a[k] != b[k]], []); self.assertEqual(set(a), set(b))

    def test_the_switch_changes_one_argument_only(self):
        """The two results alone do not show this: another start of the heading ends at the same plane here."""
        self.only_the_base_differs(RF)
        for what, new in (('heading_bias', "rng, 0.002 if RP.EDGE_WINDOW == 'pelvis' else 0.0, noise_spec"), ('last_range', "rng + (0.002 if RP.EDGE_WINDOW == 'pelvis' else 0.0), 0.0, noise_spec")):
            m = rest_feet_with('pelvis', ('rng, 0.0, noise_spec', new))
            with self.subTest(what), self.assertRaisesRegex(AssertionError, re.escape("['%s', 'to rack_front_k'] != []" % what)): self.only_the_base_differs(m)
        inside = rest_feet_with('pelvis', ('hit = rack_front_k(m, d, depth, last_range, heading_bias, noise_spec', "hit = rack_front_k(m, d, depth, last_range, heading_bias + (0.002 if RP.EDGE_WINDOW == 'pelvis' else 0.0), noise_spec"))      # inside rack_front_gap_k: its own arguments do not show it
        with self.assertRaisesRegex(AssertionError, re.escape("['to rack_front_k'] != []")): self.only_the_base_differs(inside)

    def test_points_of_the_edge(self):
        """Heights above the floor of the points that give the edge: -0.50 to 0.47 m around 0 (floor) or around the pelvis; plane, vote and heading keep theirs."""
        real, seen = RF._body_points_k, {}
        for word in RP.EDGE_WINDOWS:
            def spy(d, depth, last_range, pooled=None, K=None, base_z=0.): seen[word] = base_z; return real(d, depth, last_range, pooled=pooled, K=K, base_z=base_z)
            with mock.patch.object(RF, '_body_points_k', spy): self.fit(word)
        self.assertEqual(seen, dict(floor=0., pelvis=RF.PLACE_BASE_Z)); z = np.arange(-.2, 1.6, .01) + .003; P = np.column_stack((np.full(len(z), .5), np.zeros(len(z)), z)); K = np.eye(3); at = {}
        for word, base in seen.items(): at[word] = real(None, None, .5, pooled=(P, z), K=K, base_z=base)[1]
        for word, lo, hi in (('floor', -.2, .47), ('pelvis', RF.PLACE_BASE_Z - .5, RF.PLACE_BASE_Z + .47)): np.testing.assert_array_equal(at[word], z[(z > lo) & (z < hi)])

    def through_the_gate(self, shift):
        f = self.fit('pelvis'); g = RF.RestFromFeetGate(UP, 10., lambda *a: (f[0], f[1], f[2] + shift), -self.x, odo_xy=(self.x, self.y))
        for k in range(1, 4100):
            out = g.step(10. + .001 * k, np.zeros(3), np.array([0., 0., 9.81]), np.zeros(43), depth=np.zeros((4, 4)) if k % 100 == 0 else None)
            if out is not None: return out, g.reason
        raise AssertionError('no end')

    def test_gross_errors_are_refused(self):
        """The right fit, moved by one slot or by the gap between the racks, against the robot's own odometry. This check only stops GROSS errors. The guard allows 58 mm between fit and odometry, so
        the error of the odometry decides what passes: with those of the seven walks in rest_feet.py (11.4 to 38.6 mm, y of the program) a fit that is wrong by up to 19 to 47 mm to one side and up to 70 to 97 mm to the other. The
        figure 40 to 66 mm, which stood here before, came with the order for this test; its source is not in this repository. The guard does not look at the heading at all."""
        with mock.patch.object(RF, 'DEST_FIT_IMU_YAW', True):
            out, why = self.through_the_gate(0.); self.assertIsInstance(out, dict, why); self.assertLess(abs(out['y'] - self.y), .002)      # green control
            for shift in (PITCH_M, -PITCH_M, GAP_M, -GAP_M):
                with self.subTest(shift): out, why = self.through_the_gate(shift); self.assertEqual(out, 'not measured'); self.assertIn('odometry_lateral x', why)


def rest_feet_with(word, change=None):
    """rest_feet.py loaded anew with this value of the switch; change: (old text, new text), a planted fault in its source."""
    f = Path(RF.__file__); text = f.read_text(); m = types.ModuleType(RF.__name__ + '_again'); m.__package__, m.__file__ = RF.__package__, str(f)
    if change is not None:
        if text.count(change[0]) != 1: raise AssertionError('the text to be changed is there %d times, not once' % text.count(change[0]))
        text = text.replace(*change)
    with window(word): exec(compile(text, str(f), 'exec'), m.__dict__)
    return m


class Bound(unittest.TestCase):
    """The record names the larger error of the new window; the guard does not get wider with it."""
    OLD = dict(x=.0103, y=.0108, yaw_deg=.51, front=.0135, basis='uncalibrated head mount 0.5 deg / 2 mm assumed; largest of 10 draws, all error sources, plus the gyro term without correction (linear sum: x, y, front and yaw 0.463 '
               'mount-only plus 0.045 gyro = 0.51); single recorded run, per-frame (not per-pixel) depth noise')
    NEW = dict(x=.0139, y=.0124, yaw_deg=.69, front=.0227, basis='variant with the gap edge relative to the pelvis; uncalibrated head mount 0.5 deg / 2 mm assumed; largest of 440 combined draws on 22 pictures of 11 stands, plus '
               'the gyro term without correction')

    def test_bound_of_the_record(self):
        for word, want in (('floor', self.OLD), ('pelvis', self.NEW)):
            with self.subTest(word), window(word), mock.patch.object(RF, 'DEST_FIT_IMU_YAW', True):
                g = RF.RestFromFeetGate(UP, 10., lambda *a: (.45, 0., -.067), .45, odo_xy=(-.45, -.067))
                for k in range(1, 3000):
                    out = g.step(10. + .001 * k, np.zeros(3), np.array([0., 0., 9.81]), np.zeros(43), depth=np.zeros((4, 4)) if k % 100 == 0 else None)
                    if out is not None: break
                self.assertEqual(repr(out['err_bound']), repr(want))      # numbers, text and order
        side, ahead = .0124 + .45 * np.sin(np.radians(.69)), .0139 + .45 * (1 - np.cos(np.radians(.69))); self.assertTrue(0 <= self.NEW['front'] - np.hypot(side, ahead) < 1e-4)      # how front is formed

    def widths(self, m):
        self.assertAlmostEqual(m.ODO_RANGE_WINDOW_M, .0309, places=12); np.testing.assert_allclose(m.ODO_LAT_WINDOW, (-.058, .058), rtol=0, atol=1e-12)
        for d, ok in ((.0308, True), (.0310, False)):
            for s in (d, -d): self.assertEqual(m.odometry_guard(.45 + s, 0., (-.45, 0.)), None if ok else 'odometry_range')
        for d, ok in ((.0579, True), (.0581, False)):
            for s in (d, -d): self.assertEqual(m.odometry_guard(.45, s, (-.45, 0.)), None if ok else 'odometry_lateral')

    def test_the_guard_keeps_its_widths(self):
        """With the value of the switch at loading and at the call."""
        for word in RP.EDGE_WINDOWS:
            with self.subTest(word), window(word): self.widths(rest_feet_with(word)); self.widths(RF)

    def test_a_guard_that_follows_the_new_bound_turns_it_red(self):
        """In the two constants, or only at the call through declared_bound()."""
        for old, new, why in (("ODO_RANGE_WINDOW_M = ODO_RANGE_BAND_M + ERR_BOUND['x']", "ODO_RANGE_WINDOW_M = ODO_RANGE_BAND_M + ERR_BOUND_PELVIS['x']", r'0\.0345 != 0\.0309'),
                              ("ODO_LAT_WINDOW = (-(ODO_LAT_UP_M + ERR_BOUND['y']), ODO_LAT_UP_M + ERR_BOUND['y'])", "ODO_LAT_WINDOW = (-(ODO_LAT_UP_M + ERR_BOUND_PELVIS['y']), ODO_LAT_UP_M + ERR_BOUND_PELVIS['y'])", r'0\.0596'),
                              ('<= ODO_RANGE_WINDOW_M):', "<= ODO_RANGE_BAND_M + declared_bound()['x']):", "None != 'odometry_range'"),
                              ('if not (ODO_LAT_WINDOW[0] <= dlat <= ODO_LAT_WINDOW[1]):', "if not (abs(dlat) <= ODO_LAT_UP_M + declared_bound()['y']):", "None != 'odometry_lateral'")):
            m = rest_feet_with('pelvis', (old, new))
            with self.subTest(new), window('pelvis'), self.assertRaisesRegex(AssertionError, why): self.widths(m)


CALL_AS_IT_IS = lambda text: text


def statements(module, test, has, arguments, change):
    """The one 'if' of this module with this condition, exactly as it stands there, as a function of these arguments; change: a planted fault in its text."""
    at = [n for n in ast.walk(ast.parse(Path(module.__file__).read_text())) if isinstance(n, ast.If) and test in ast.unparse(n.test)]
    if len(at) != 1 or has not in ast.unparse(at[0]): raise AssertionError('the call site in %s is not where it was' % module.__name__)
    old = ast.unparse(at[0]); new = change(old); space = dict(vars(module))
    if change is not CALL_AS_IT_IS and new == old: raise AssertionError('the planted fault changed nothing')
    exec('def f(%s):\n' % arguments + textwrap.indent(new, '    '), space); return space['f']


def call_site(change=CALL_AS_IT_IS):
    """carry.py: the statements that lay the sensors of a tick ready for the hook."""
    return statements(CA, "'tick_hook'", 'sensor_feed = ', 'self, obs', change)


def hand_over(change=CALL_AS_IT_IS):
    """insert_cont.Continuation.update: the statements that hand them to the hook. An exception of the hook ends in hook_error there."""
    return statements(IC, 'self.tick_hook is not None', 'self.tick_hook(', 'self, t, joints, leg_done', change)


class Chain:
    """carry.py (the statements that lay the sensors ready) -> insert_cont.Continuation.update (the statements that hand them over) -> run_b_rest (hook) -> rest_feet.GateFeeder -> RestFromFeetGate -> odometry_guard.
    The statements and everything after them are the program's own; made up are the objects around them (the carry and the continuation, which is in the state 'hold' throughout). skill: the walking program with its leg load."""
    def __init__(self, skill, change=CALL_AS_IT_IS, imu=UP, hand=CALL_AS_IT_IS):
        self.lines, self.pairs, self.feed, self.hand = [], [], call_site(change), hand_over(hand)
        self.c = NS(log=self.lines.append, t0=None, hold_s=None, wrist_req_done=False, tick_hook=True, sensor_feed=None, hook_error=None, state='hold')
        self.hook = self.c.tick_hook = RR.make_rest_hook(self.c, Path(ROOT)); self.carry = NS(nav=NS(skill=skill), _cont=self.c, imu=imu)

    def tick(self, t, joints, rates, gyro, accel, depth=None):
        real = RF.odometry_guard
        def spy(a, b, odo): self.pairs.append(None if odo is None else tuple(float(v) for v in odo)); return real(a, b, odo)
        with mock.patch.object(RF, 'odometry_guard', spy), mock.patch.dict(os.environ, dict(TRIM_RUN_B='rest', TRIM_RUN_B_DEPTH='full')):
            self.feed(self.carry, NS(t=t, joints=joints, rates=rates, gyro=gyro, accel=accel, depth=depth)); self.hand(self.c, t, joints, True)
        if self.c.hook_error is not None: raise RuntimeError('the hook failed: ' + self.c.hook_error)      # a planted fault must be refused by the guard, not end in an error
        return self.hook.state()


# wrong sources of the position, each planted in the text of the call site itself
PROGRAM_Y = lambda s: s.replace('odo, by_load = gate_position(self.nav, self._cont, odo)', '_, by_load = gate_position(self.nav, self._cont, odo)')
LEG_X = lambda s: s.replace('odo, by_load = gate_position(self.nav, self._cont, odo)', 'odo, by_load = gate_position(self.nav, self._cont, odo)\n    odo = self.nav.skill.leg_load.p')
SWAPPED = lambda s: s.replace('[float(odo[0]), float(odo[1])]', '[float(odo[1]), float(odo[0])]')
# and in the text of the hand-over in insert_cont.py
HAND_PROGRAM = lambda s: s.replace('dict(self.sensor_feed)', "dict(self.sensor_feed, odometry_xy=self.sensor_feed['program_xy'])")
HAND_SWAPPED = lambda s: s.replace('dict(self.sensor_feed)', "dict(self.sensor_feed, odometry_xy=self.sensor_feed['odometry_xy'] and self.sensor_feed['odometry_xy'][::-1])")      # after the gate the leg load gives none


@unittest.skipUnless(ROOT, 'TRIM_ROOT needed')
class CallSite(unittest.TestCase):
    """TRIM_LEG_LOAD=1: the guard compares with x of the walking program and y of the LEG LOAD. The two y are 95 mm apart here, as in a recorded walk from S13."""
    def drive(self, change=CALL_AS_IT_IS, leg_load='1', hand=CALL_AS_IT_IS):
        LG.Gate.setUpClass(); g = LG.Gate('walk'); g.setUp(); self.addCleanup(g.doCleanups); g.walk(); self.program = tuple(float(v) for v in g.s.p); self.want = self.program[0], float(g.s.leg_load.p[1]); fit = (.455, 0., -.022); picture = np.zeros((540, 960), np.float32)
        with mock.patch.dict(os.environ, TRIM_LEG_LOAD=leg_load), mock.patch.object(RF, 'transit_rest_fit', lambda *a, **k: fit):
            h = Chain(g.s, change, hand=hand); h.c.wrist_req_done = True
            for k in range(4100):
                if h.tick(30. + .001 * k, LG.Q, np.zeros(43), np.zeros(3), np.array([0., 0., 9.81]), picture if k % 100 == 0 else None) in RR.FINAL_STATES: break
        return h

    def right(self, h):
        self.assertEqual(set(h.pairs), {self.want}); self.assertGreaterEqual(len(h.pairs), RP.REST_CONS_N); self.assertEqual(h.hook.state(), 'accepted', h.lines[-3:]); self.assertEqual((h.hook.record()['x'], h.hook.record()['y']), (-.455, -.022))

    def test_y_of_the_leg_load_reaches_the_guard(self):
        self.right(self.drive()); np.testing.assert_allclose(self.want, (LG.PROGRAM[0], -.0218), rtol=0, atol=1e-12); self.assertGreater(abs(self.want[1] - self.program[1]), .09)

    def test_a_wrong_source_turns_it_red(self):
        for name, plant, why in (('y of the program', dict(change=PROGRAM_Y), 'odometry_lateral'), ('x of the leg load', dict(change=LEG_X), 'odometry_range'), ('x and y exchanged', dict(change=SWAPPED), 'odometry_range'),
                                 ('hand-over: place of the program', dict(hand=HAND_PROGRAM), 'odometry_lateral'), ('hand-over: x and y exchanged', dict(hand=HAND_SWAPPED), 'odometry_range')):
            with self.subTest(name):
                h = self.drive(**plant)
                with self.assertRaises(AssertionError): self.right(h)
                self.assertEqual(h.hook.state(), 'not_measured'); self.assertIn('last fit: ' + why, h.lines[-1])

    def test_without_the_leg_load_it_is_the_y_of_the_program(self):
        h = self.drive(leg_load='0'); self.assertEqual(set(h.pairs), {self.program}); self.assertEqual(h.hook.state(), 'not_measured')


@unittest.skipUnless(ROOT and WALK, 'TRIM_ROOT and REST_EDGE_WALK needed')
class RecordedWalk(unittest.TestCase):
    """A stored walk through the real gate: every tick from the take-over on goes to the walking program's odometry, to the leg load and, from the gate on, through the chain above; every head picture of the record to the real fit.
    This shows what the gate does with the robot's own numbers. It does not show that the place is right."""
    @classmethod
    def setUpClass(cls):
        r = Path(WALK)
        with np.load(r / 'bus.npz') as z: cls.s, cls.ctrl = z['sensors'], z['ctrl']
        with np.load(r / 'insert_inputs.npz') as z: cls.att, cls.k0 = z['attitude'], int(round(float(z['t'].ravel()[0]) * 1000))
        text = (r.parent / (r.name + '.stdout')).read_text(); gate = re.search(r'run B rest: gate open at ([0-9.]+) s; .*?odometry_xy \[([-0-9.]+), ([-0-9.]+)\]', text)
        cls.gate_ms, cls.logged = int(round(float(gate[1]) * 1000)), np.array([float(gate[2]), float(gate[3])]); cls.said = re.search(r'run B rest: rest pose not measured at ([0-9.]+) s: (.*)', text)
        cls.pictures = {int(f.name[:5]): f for f in sorted((r / 'carry').glob('*.npz'))}; cls.legs = [x for x in json.load(open(r / 'transit_legs.json')) if x['kind'] == 'lat_hold']; cls.m = mj.MjModel.from_xml_path(str(Path(ROOT) / 'approach.xml'))
        cls.walked = cls.walk()

    @classmethod
    def walk(cls):
        """The recorded rows through the real LocoSkill._odometry with its leg load, one block every 20 ms. The start is a constant that this record does not name: it is set so that the program ends at the place it logged at
        the gate; the lengths of the legs do not depend on it."""
        with mock.patch.object(LO, 'LEG_LOAD_ON', True), mock.patch.object(LO, 'LegLoad', LegLoad, create=True):
            g = LG.Gate('walk'); g.m = cls.m; g.new(); s = g.s; s.p[:] = 0.; at = {}
            for k in range(cls.k0, cls.gate_ms):
                if k % 20 == 0: s.quat = cls.att[k - cls.k0].copy(); s._odometry(cls.s[k, :43]); at[k] = s.p.copy(), s._fwd()
                s.leg_load.ring_push(cls.ctrl[k])
        cls.why = s.leg_load.unusable(); start = cls.logged - s.p; s.p, s.leg_load.p = s.p + start, s.leg_load.p + start; return s, at, start

    def test_the_replayed_program_walks_as_recorded(self):
        for leg in self.legs:
            a, b = [int(round(1000 * x)) for x in (leg['t_end'] - leg['duration_s'], leg['t_end'])]; (p0, _), (p1, f) = self.walked[1][a], self.walked[1][b]; d = p1 - p0
            np.testing.assert_allclose([d @ f, d @ [-f[1], f[0]]], [leg['forward_m'], leg['lateral_m']], rtol=0, atol=1e-9)
        self.assertEqual(self.why, '')      # no block of the whole walk was refused beyond the normal one

    def go(self, word, leg_load, change=CALL_AS_IT_IS, shift=0.):
        s = self.walked[0]; s.leg_load.stopped = False; real = RF.transit_rest_fit; fits = []

        def fit(*a, **k):
            f = real(*a, **k); f = None if f is None else (f[0], f[1], f[2] + shift); fits.append(f); return f
        with window(word), mock.patch.dict(os.environ, TRIM_LEG_LOAD=leg_load), mock.patch.object(RF, 'DEST_FIT_IMU_YAW', True), mock.patch.object(RF, 'transit_rest_fit', fit):
            h = Chain(s, change); h.fits = fits; h.c.wrist_req_done = True
            for k in range(self.gate_ms, len(self.s)):
                h.carry.imu = self.att[k - self.k0]; picture = None
                if k in self.pictures:      # stored is every second pixel of the head picture, and the fit takes just these again
                    with np.load(self.pictures[k]) as z: picture = RF.carry_to_full(z['depth'])
                if h.tick(k * .001, self.s[k, :43], self.s[k, 43:86], self.s[k, 86:89], self.s[k, 89:92], picture) in RR.FINAL_STATES: break
        h.end = round(k * .001, 3); return h

    def test_as_the_run_was(self):
        """Switch off, y of the program: the end that the run itself wrote, word for word."""
        h = self.go('floor', '0'); self.assertIsNotNone(self.said); self.assertEqual((h.hook.state(), '%.3f' % h.end), ('not_measured', self.said[1])); self.assertIn(self.said[2], h.lines[-1])

    def test_leg_load_and_both_windows(self):
        """y of the leg load: the walk's own fits are accepted, with x of the program and y of the leg load at the guard. The window moves the sideways place of this walk by half a millimetre only: what refused this walk was the y
        of the program, not the window. The numbers are those of this program on this record (to notice a change), not the true place."""
        got = {}
        for word in RP.EDGE_WINDOWS:
            h = got[word] = self.go(word, '1'); s = self.walked[0]; self.assertEqual(h.hook.state(), 'accepted', h.lines[-2:]); self.assertEqual(set(h.pairs), {(float(s.p[0]), float(s.leg_load.p[1]))}); self.assertEqual((h.end, len(h.fits)), (38.8, 5))
            r = h.hook.record(); np.testing.assert_allclose([r[k] for k in ('x', 'y', 'yaw')], WALK_RECORD[word], rtol=0, atol=1e-7)
        self.assertEqual([f[:2] for f in got['floor'].fits], [f[:2] for f in got['pelvis'].fits]); self.assertAlmostEqual(float(self.walked[0].leg_load.p[1]), WALK_LEG_Y, places=6)

    def test_the_y_of_the_program_is_refused_with_both_windows(self):
        for word, change, leg_load in (('pelvis', CALL_AS_IT_IS, '0'), ('pelvis', PROGRAM_Y, '1'), ('floor', PROGRAM_Y, '1')):
            with self.subTest(word, leg_load=leg_load): h = self.go(word, leg_load, change); self.assertEqual(h.hook.state(), 'not_measured'); self.assertIn('fit refusals: odometry_lateral x30', h.lines[-1])

    def test_gross_errors_of_the_real_fits_are_refused(self):
        """Only gross errors: see Edge.test_gross_errors_are_refused."""
        for shift in (PITCH_M, -PITCH_M, GAP_M, -GAP_M):
            with self.subTest(shift): h = self.go('pelvis', '1', shift=shift); self.assertEqual(h.hook.state(), 'not_measured'); self.assertIn('fit refusals: odometry_lateral x30', h.lines[-1])


# this program on the walk transit-s73-S13-legs2-r1: x (m), y (m), yaw (deg) of the record at 38.8 s, and y of the leg load at the gate (m)
WALK_RECORD = dict(floor=(-.4551260278965646, -.02184234979597674, 13.266174053061587), pelvis=(-.4551260278965646, -.022333679706082632, 13.266174053061587))
WALK_LEG_Y = -.01120975


if __name__ == '__main__':
    unittest.main()
