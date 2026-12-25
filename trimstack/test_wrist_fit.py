"""wrist_fit: flag, bad inputs, every refusal limit, start order at the walk end, and equality with the prototype on saved frames.

The saved-frame tests need two folders and are skipped if one of the variables is not set. No depth frame is committed.
  TRIM_WRIST_FIT_RUN    recorded run with wrist_root, library.json and inhand_calibration.json
  TRIM_WRIST_FIT_STUDY  folder of the study with tframes/ and out/ (results of the prototype)
"""
import json
import os
import unittest
from pathlib import Path
from unittest import mock
import numpy as np
from . import inhand as ih
from . import wrist_fit as wf

RUN, STUDY = (os.environ.get('TRIM_WRIST_FIT_' + x) for x in ('RUN', 'STUDY'))
LIB_ID = 'part1-83-66784-c80'
ON = {wf.FLAG: '1'}
JOINTS = np.zeros(43)
DEPTH = np.zeros((540, 960), np.float32)


def _bare():
    """WristFit without CAD and robot model, for the checks and the start order."""
    w = object.__new__(wf.WristFit)
    w.root, w.path, w.cal, w.prior, w.front = 'root', 'cad', None, np.eye(4), np.asarray(wf.FRONT_PART1)
    return w


def _reg(ok, residual=1., x=0.):
    T = np.eye(4)
    T[0, 3] = x
    return dict(ok=ok, reason='registered' if ok else 'ambiguous fit', T_wrist_part=T.tolist() if ok else None, selected_dense_residual_mm=residual)


class TestFlagAndInputs(unittest.TestCase):
    def test_default_is_off(self):
        env = {k: v for k, v in os.environ.items() if k != wf.FLAG}
        with mock.patch.dict(os.environ, env, clear=True), mock.patch.object(ih, 'estimate_in_hand', side_effect=AssertionError('called')):
            self.assertFalse(wf.enabled())
            for r in (_bare().walk_end(DEPTH, JOINTS, 0.), _bare().waiting_point(DEPTH, JOINTS, np.eye(4), 0.)):
                self.assertFalse(r['ok'])
                self.assertIsNone(r['T_wrist_part'])
                self.assertIn('is off', r['reason'])

    def test_no_other_module_of_the_package_uses_it(self):
        here, own = Path(__file__).resolve().parent, ('wrist_fit.py', 'test_wrist_fit.py', 'wrist_fit_bg.py', 'test_wrist_fit_bg.py', 'rack_fit.py', 'test_rack_fit.py',
                                                             'test_run_b_wrist.py', 'test_run_b_live.py', 'run_b_assembly.py', 'test_run_b_start.py',
                                                             'test_run_b_assembly.py', 'run_b_replay.py', 'test_run_b_replay.py', 'test_run_b_rack.py')      # run B (TRIM_RUN_B=1, default off), by name
        users = [p.name for p in here.glob('*.py') if p.name not in own and 'wrist_fit' in p.read_text()]
        self.assertEqual(users, [])

    def test_bad_inputs_are_refused(self):
        bad_j, bad_T, mirror, scaled = JOINTS.copy(), np.eye(4), np.diag([1., 1., -1., 1.]), np.eye(4)
        bad_j[3], bad_T[0, 3] = np.nan, np.nan
        scaled[:3, :3] *= 1.01
        both = [(DEPTH, JOINTS, age, 'stale frame') for age in (.1501, -.001, np.nan, None, 'x')]
        both += [(d, JOINTS, 0., 'depth image invalid') for d in (None, [[0.]], DEPTH[:, :900], DEPTH[::2, ::2], DEPTH.T, DEPTH[..., None],
                                                                 DEPTH.astype(np.uint16))]
        both += [(DEPTH, j, 0., 'joint values missing') for j in (bad_j, JOINTS[:42], None, 'x')]
        with mock.patch.dict(os.environ, ON), mock.patch.object(wf.WristFit, '_estimate', side_effect=AssertionError('called')), \
                mock.patch.object(ih, 'estimate_in_hand', side_effect=AssertionError('called')):
            for d, j, age, why in both:
                for r in (_bare().waiting_point(d, j, np.eye(4), age), _bare().walk_end(d, j, age)):
                    self.assertEqual((r['ok'], r['reason'], r['T_wrist_part']), (False, why, None))
            for T, why in ((bad_T, 'start pose invalid'), (mirror, 'start pose invalid'), (scaled, 'start pose invalid'), (np.eye(3), 'start pose invalid'),
                           ([[1.], [1., 2.]], 'start pose invalid'), (None, 'no earlier estimate')):
                r = _bare().waiting_point(DEPTH, JOINTS, T, 0.)
                self.assertEqual((r['ok'], r['reason'], r['T_wrist_part']), (False, why, None))

    def test_age_of_exactly_150_ms_is_accepted(self):
        with mock.patch.dict(os.environ, ON), mock.patch.object(wf.WristFit, '_estimate', return_value=dict(ok=True)):
            self.assertTrue(_bare().waiting_point(DEPTH, JOINTS, np.eye(4), .150)['ok'])

    def test_constructor_refuses_bad_calibration_and_library_pose(self):
        X, C = np.eye(4), np.eye(6)
        nanX, nanC = X.copy(), C.copy()
        nanX[0, 0] = nanC[0, 0] = np.nan
        for cal, prior in ((dict(X=nanX, cov=C), X), (dict(X=X, cov=nanC), X), (dict(X=X, cov=None), X), (dict(X=X, cov=np.eye(3)), X),
                           (dict(X=np.eye(3), cov=C), X), (dict(X=X, cov=C), nanX), (dict(X=X, cov=C), None)):
            with mock.patch.object(ih, '_cad', side_effect=AssertionError('loaded')), self.assertRaisesRegex(ValueError, 'invalid'):
                wf.WristFit('root', 'cad', cal, prior)

    def test_only_the_value_1_switches_on(self):
        for value in ('0', '', 'true', '2'):
            with mock.patch.dict(os.environ, {wf.FLAG: value}):
                self.assertFalse(wf.enabled(), value)

    def test_what_is_a_pose(self):
        last_row, almost = np.eye(4), np.eye(4)
        last_row[3, 0], almost[0, 0] = 1e-3, 1.001
        self.assertEqual([bool(wf._is_pose(T)) for T in (np.eye(4), last_row, almost)], [True, False, False])

    def test_numerical_failure_is_a_refusal(self):
        for e in (np.linalg.LinAlgError, ValueError, ZeroDivisionError, FloatingPointError):
            with mock.patch.dict(os.environ, ON), mock.patch.object(wf.WristFit, '_estimate', side_effect=e()):
                r = _bare().waiting_point(DEPTH, JOINTS, np.eye(4), 0.)
            self.assertEqual((r['ok'], r['reason']), (False, 'numerical failure: ' + e.__name__))


class TestLimits(unittest.TestCase):
    """The numbers are written out here on purpose: changing a limit in the module must fail a test."""
    GOOD = dict(gate=dict(ok=True, reason='registered'), rivals=[(10., 5., 1.151)], residual_mm=.60, through=.02, cover=(.05, 1500, .15), spread=(3.99, 1.49),
                env=(60., 20.), moved=(34.99, 5.99))

    def why(self, **change):
        return wf.WristFit._refusals(**{**self.GOOD, **change})

    def test_all_values_at_their_limit_are_accepted(self):
        self.assertEqual(self.why(), [])
        self.assertEqual(self.why(rivals=[]), [])

    def test_each_limit_refuses_alone(self):
        nan = float('nan')
        for change, text in ((dict(gate=dict(ok=False, reason='low explanation')), 'gate: low explanation'), (dict(rivals=[(10., 5., 1.15)]), 'second pose'),
                             (dict(rivals=[(10., 5., 2.), (4., 0., 1.0)]), 'second pose'), (dict(rivals=[(10., 5., nan)]), 'second pose'),
                             (dict(residual_mm=.601), 'residual too large'), (dict(residual_mm=nan), 'residual too large'),
                             (dict(through=.0201), 'camera sees through the part'), (dict(through=nan), 'camera sees through the part'),
                             (dict(cover=(.0501, 9999, 0.)), 'part covered by something else'), (dict(cover=(nan, 9999, 0.)), 'part covered by something else'),
                             (dict(cover=(0., 1499, 0.)), 'too little of the part in view'), (dict(cover=(0., 9999, .1501)), 'no depth on the part'),
                             (dict(cover=(0., 9999, nan)), 'no depth on the part'),
                             (dict(spread=(4., 0.)), 'thirds disagree'), (dict(spread=(0., 1.5)), 'thirds disagree'),
                             (dict(env=(60.1, 0.)), 'outside creep envelope'), (dict(env=(0., 20.1)), 'outside creep envelope'),
                             (dict(moved=(35., 0.)), 'moved too far from the start pose'), (dict(moved=(0., 6.)), 'moved too far from the start pose')):
            self.assertEqual(self.why(**change), [text], change)

    def test_what_counts_as_another_pose(self):
        self.assertEqual([bool(wf.WristFit._differs(d)) for d in ((3.99, 1.49), (4., 0.), (0., 1.5))], [False, True, True])


class TestMask(unittest.TestCase):
    def test_margin_of_every_robot_link(self):
        """Numbers written out on purpose. Every link of the robot model must have a margin; parts and racks must have none."""
        margin = lambda name: next((x for k, x in wf.MASK if name.startswith(k)), None)
        for names, want in ((('right_wrist_yaw_link', 'right_hand_thumb_1_link', 'right_elbow_link'), .012), (('right_shoulder_pitch_link', 'right_shoulder_yaw_link'), .020),
                            (('torso_link', 'waist_yaw_link', 'head_link'), .030),
                            (('pelvis', 'left_shoulder_roll_link', 'left_hand_index_0_link', 'left_knee_link', 'right_hip_pitch_link', 'right_ankle_roll_link'), .050),
                            (('part_S15', 'target_cart', 'source_cart', 'world', 'floor'), None)):
            self.assertEqual({margin(x) for x in names}, {want}, names)

    def test_only_right_hand_wrist_and_elbow_may_cover_the_part(self):
        self.assertEqual(wf.HAND, ('right_wrist', 'right_hand', 'right_elbow'))
        self.assertEqual((wf.HIDDEN_M, wf.ON_PART_M, wf.HIDDEN_MAX, wf.HIDDEN_N, wf.BLIND_MAX), (.006, .004, .05, 1500, .15))


class TestStartOrder(unittest.TestCase):
    def run_order(self, regs, fits):
        """regs: registration results in call order; fits: x offset of the start pose -> fit accepted or not."""
        calls, tried = [], []

        def fit(self_, depth, joints, last):
            tried.append(round(float(last[0, 3]), 3))
            ok = fits[tried[-1]]
            return dict(ok=ok, reason='accepted' if ok else 'second pose', T_wrist_part=last.tolist() if ok else None)

        def register(root, cam, depth, joints, prior, path, age_s, **kw):
            self.assertEqual((root, cam, path, age_s, sorted(kw)), ('root', 'wrist_cam', 'cad', .1, ['calibration', 'fast', 'selection']))
            self.assertIs(kw['calibration'], self.cal)
            calls.append((np.asarray(prior)[:3, 3].round(4).tolist(), kw['selection'], kw['fast']))
            return regs[len(calls) - 1]
        with mock.patch.dict(os.environ, ON), mock.patch.object(ih, 'estimate_in_hand', register), mock.patch.object(wf.WristFit, '_estimate', fit):
            w = _bare()
            w.cal = self.cal = dict(X=np.eye(4), cov=np.eye(6))
            return w.walk_end(DEPTH, JOINTS, .1), calls, tried

    def test_one_registration_is_enough(self):
        r, calls, tried = self.run_order([_reg(True, .5, .1)], {.1: True})
        self.assertEqual((r['ok'], r['start'], r['registrations'], tried), (True, 'library pose', (1, 1), [.1]))
        self.assertEqual(calls, [([0., 0., 0.], '4l', True)])

    def test_other_six_after_a_refused_registration(self):
        regs = [_reg(False), _reg(True, .5, .1), _reg(True, .3, .2), _reg(False), _reg(True, .4, .3), _reg(False), _reg(False)]
        r, calls, tried = self.run_order(regs, {.2: True})
        self.assertEqual((r['ok'], r['start'], r['registrations'], tried), (True, 'seed 2', (3, 7), [.2]))
        self.assertEqual(r['first_reason'], 'registration: ambiguous fit')
        self.assertEqual([c[0] for c in calls], [list(o) for o in ih.DOCK_SEED_OFFSETS])

    def test_other_six_after_a_refused_fit_do_not_repeat_the_first(self):
        regs = [_reg(True, .1, .9), _reg(True, .5, .1)] + [_reg(False)] * 5
        r, calls, tried = self.run_order(regs, {.9: False, .1: True})
        self.assertEqual((r['ok'], r['start'], tried, len(calls)), (True, 'seed 1', [.9, .1], 7))

    def test_refused_when_nothing_registers_or_the_second_fit_fails(self):
        r, calls, tried = self.run_order([_reg(False)] * 7, {})
        self.assertEqual((r['ok'], r['T_wrist_part'], r['start'], r['registrations'], tried, len(calls)), (False, None, None, (0, 7), [], 7))
        r, _, tried = self.run_order([_reg(False), _reg(True, .5, .1), _reg(True, .6, .2)] + [_reg(False)] * 4, {.1: False, .2: True})
        self.assertEqual((r['ok'], r['T_wrist_part'], tried), (False, None, [.1]))

    def test_refused_when_the_first_fit_fails_and_nothing_else_registers(self):
        r, calls, tried = self.run_order([_reg(True, .5, .1)] + [_reg(False)] * 6, {.1: False})
        self.assertEqual((r['ok'], r['T_wrist_part'], r['start'], r['registrations'], tried, len(calls)), (False, None, 'library pose', (1, 7), [.1], 7))
        self.assertEqual((r['reason'], r['first_reason']), ('second pose', 'second pose'))

    def test_registration_without_a_residual_is_not_a_start(self):
        r, _, tried = self.run_order([_reg(False), _reg(True, None, .1), _reg(True, np.nan, .2), _reg(True, .9, .3)] + [_reg(False)] * 3, {.3: True})
        self.assertEqual((r['ok'], r['start'], tried), (True, 'seed 3', [.3]))

    def test_error_in_a_registration_is_a_refusal(self):
        with mock.patch.dict(os.environ, ON), mock.patch.object(ih, 'estimate_in_hand', side_effect=ValueError):
            r = _bare().walk_end(DEPTH, JOINTS, 0.)
        self.assertEqual((r['ok'], r['reason'], r['registrations']), (False, 'registration: numerical failure: ValueError', (0, 7)))

    def test_same_keys_in_every_result(self):
        results = [self.run_order([_reg(True, .5, .1)], {.1: True})[0], self.run_order([_reg(False)] * 7, {})[0]]
        with mock.patch.dict(os.environ, ON):
            results.append(_bare().walk_end(DEPTH, JOINTS, 9.))
        for r in results:
            self.assertLessEqual({'ok', 'reason', 'T_wrist_part', 'start', 'registrations', 'first_reason'}, set(r))


SAME_NUMBERS = ('points', 'dense_residual_mm', 'seen_through', 'second', 'spread_mm', 'spread_deg', 'moved_mm', 'moved_deg', 'inlier_fraction',
                'sigma_t_mm', 'sigma_r_deg', 'envelope_off_mm', 'envelope_rot_deg')
GUARD = ('part covered by something else', 'too little of the part in view', 'no depth on the part')
REFUSED = ('p24__P4 part flipped z', 'p24__P3 start flipped z', 'p24__P5slotonly', 'p24__P8gone', 'p21__P1 start +30 mm x')


@unittest.skipUnless(RUN and STUDY, 'saved frames not tested: set TRIM_WRIST_FIT_RUN and TRIM_WRIST_FIT_STUDY')
class TestSavedFrames(unittest.TestCase):
    def test_gate_limits(self):
        good = self.ref['w22__m2_n0']
        for change, text in ((dict(inliers=10 ** 9), 'gate: weak CAD match'), (dict(inlier_fraction=1.01), 'gate: low explanation'),
                             (dict(residual_mm=0.), 'gate: residual too large'), (dict(prior_mm=0.), 'gate: far from grasp prior'),
                             (dict(prior_deg=0.), 'gate: far from grasp prior'), (dict(sigma_t_mm=0.), 'gate: weak covariance'),
                             (dict(sigma_r_deg=0.), 'gate: weak covariance')):
            with mock.patch.dict(os.environ, ON), mock.patch.dict(ih.GATE, change):
                self.assertEqual(self.fit.waiting_point(*self.frame(good['frame']), good['last'], 0.)['reason'], text, change)

    def test_see_through(self):
        good = self.ref['w22__m2_n0']
        depth, T = self.frame(good['frame'])[0], np.asarray(good['r']['T_wrist_part'])
        see = lambda d: self.fit._seen_through(d, T[:3, :3], T[:3, 3])
        self.assertEqual((see(np.zeros_like(depth)), see(np.full_like(depth, .05)), see(np.full_like(depth, 5.))), (1., 1., 1.))
        half = np.full_like(depth, .05)
        half[:, ::2] = 5.                           # pixels without a valid depth do not count
        self.assertEqual(see(half), 1.)

    def test_every_mesh_of_the_robot_is_masked(self):
        m = ih._kinematics(str(Path(self.fit.root).resolve()))
        name = lambda g: m.body(m.geom_bodyid[int(g)]).name
        gid = {int(g) for g in np.unique(ih._mesh_samples(str(Path(self.fit.root).resolve()))[0])}
        robot = {g for g in gid if not name(g).startswith(('part_', 'target_', 'source_')) and name(g) != 'world'}
        self.assertEqual({l[0] for l in self.fit.links}, robot)
        self.assertEqual({name(g) for g in robot if 'shoulder' in name(g) and name(g).startswith('right')},
                         {'right_shoulder_%s_link' % x for x in ('pitch', 'roll', 'yaw')})
        self.assertTrue(self.fit.hand and all(name(g).startswith(wf.HAND) for g in self.fit.hand))

    def test_margin_of_each_link_is_used(self):
        """A point is on a link up to the margin of THAT link and not beyond it: measured from a surface sample, outwards."""
        joints = self.frame(self.ref['w22__m2_n0']['frame'])[1]
        m, d = ih._fk(self.fit.root, joints)
        name = lambda g: m.body(m.geom_bodyid[int(g)]).name
        seen = set()
        for link in self.fit.links:
            g, tree = link[:2]
            want = next(x for k, x in wf.MASK if name(g).startswith(k))
            low = tree.data[tree.data[:, 2].argmin()]                    # lowest sample in the geom frame; below it only this distance counts
            p = np.array([low - [0., 0., want - .0005], low - [0., 0., want + .0005]])
            world = p @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
            on = self.fit._on_link(world, link, d)
            self.assertEqual(on.tolist(), [True, False], name(g))
            seen.add(want)
        self.assertEqual(seen, {.012, .020, .030, .050})

    def covered(self, name, share, front=.012):
        """Saved picture; left of a column, a surface 12 mm in front of the part covers about `share` of the part.
        front=None: no depth there instead."""
        good = self.ref[name]
        depth, joints = self.frame(good['frame'])
        T, X, K = np.asarray(good['r']['T_wrist_part']), self.fit.cal['X'], ih.intrinsics(depth.shape)
        q = (self.fit.V @ T[:3, :3].T + T[:3, 3] - X[:3, 3]) @ X[:3, :3]
        u, v = np.round(q[:, 0] / q[:, 2] * K[0, 0] + K[0, 2]).astype(int), np.round(q[:, 1] / q[:, 2] * K[1, 1] + K[1, 2]).astype(int)
        ok = (u >= 0) & (u < depth.shape[1]) & (v >= 0) & (v < depth.shape[0])
        u, v, z = u[ok], v[ok], q[ok, 2]
        see = np.abs(depth[v, u] - z) < .004
        u, v = u[see], v[see]
        k = u < np.quantile(u, share)
        depth = depth.copy()
        depth[v[k], u[k]] = depth[v[k], u[k]] - front if front else 0.          # front None: no depth there
        return depth, joints, T, good['last']

    def test_guard_measures_the_covered_share_without_the_mask(self):
        for share in (0., .1, .3):
            depth, joints, T, _ = self.covered('w22__m2_n0', share)
            hidden, n, blind = self.fit._hidden(depth, joints, T[:3, :3], T[:3, 3])
            self.assertGreater(n, 2000)
            self.assertLess(blind, .1)
            self.assertTrue(abs(hidden - share) < .5 * share + .002, (share, hidden))      # columns of samples, not of pixels
        self.assertEqual(self.fit._hidden(np.full_like(depth, np.nan), joints, T[:3, :3], T[:3, 3]), (1., 0, 1.))      # nothing measured: not free

    def test_guard_counts_the_part_without_depth(self):
        usual = self.fit._hidden(*self.covered('w22__m2_n0', 0.)[:2], *self.pose('w22__m2_n0'))[2]
        depth, joints, T, last = self.covered('w22__m2_n0', .6, front=None)
        hidden, n, blind = self.fit._hidden(depth, joints, T[:3, :3], T[:3, 3])
        self.assertTrue(.08 < blind - usual < .20, (usual, blind))              # 60 % of the visible part, but the hand hides most of the part
        with mock.patch.dict(os.environ, ON):
            r = self.fit.waiting_point(depth, joints, last, 0.)
        self.assertEqual((r['ok'], 'no depth on the part' in r['reason']), (False, True), r['reason'])

    def pose(self, name):
        T = np.asarray(self.ref[name]['r']['T_wrist_part'])
        return T[:3, :3], T[:3, 3]

    def test_answer_of_the_fit_depends_on_the_guard(self):
        """The limits of the guard decide in waiting_point, on a real picture: covered, too few pixels, no depth."""
        with mock.patch.dict(os.environ, ON):
            depth, joints, T, last = self.covered('w22__m2_n0', 0.)
            self.assertTrue(self.fit.waiting_point(depth, joints, last, 0.)['ok'])
            for value, text in (((.051, 9999, 0.), 'part covered by something else'), ((0., 1499, 0.), 'too little of the part in view'), ((0., 9999, .151), 'no depth on the part')):
                with mock.patch.object(self.fit, '_hidden', return_value=value):
                    r = self.fit.waiting_point(depth, joints, last, 0.)
                self.assertEqual((r['ok'], r['reason'], r['T_wrist_part'], r['hidden'], r['hidden_n'], r['blind']), (False, text, None) + value)
            depth, joints, T, last = self.covered('w22__m2_n0', .3)
            r = self.fit.waiting_point(depth, joints, last, 0.)
            self.assertEqual((r['ok'], r['hidden'] > wf.HIDDEN_MAX), (False, True))

    def test_mask_and_guard_treat_the_links_differently(self):
        """No picture with the own shoulder in view is saved here, so the wiring is checked with a link that claims every point: any link takes
        its points out of the cloud, but only right hand, wrist and elbow excuse a cover."""
        depth, joints, T, last = self.covered('w22__m2_n0', .3)
        m = ih._kinematics(str(Path(self.fit.root).resolve()))
        name = lambda link: m.body(m.geom_bodyid[link[0]]).name
        for part, excused in (('right_shoulder', False), ('left_hand', False), ('torso', False), ('right_hand_index', True)):
            g = next(x[0] for x in self.fit.links if name(x).startswith(part))
            with mock.patch.object(self.fit, '_on_link', side_effect=lambda W, link, d: np.full(len(W), link[0] == g)):
                self.assertEqual(len(self.fit._cloud(depth, joints, T[:3, 3])[0]), 0, part)
                self.assertEqual(self.fit._hidden(depth, joints, T[:3, :3], T[:3, 3])[0] == 0., excused, part)

    def test_guard_and_see_through_look_at_the_pose_found(self):
        """Not at the start pose, and not at any other candidate."""
        depth, joints, T, last = self.covered('w22__m2_n0', 0.)
        start = np.asarray(last, float).copy()
        start[:3, 3] += [.004, -.003, .002]
        seen = []
        real = self.fit._hidden, self.fit._seen_through
        with mock.patch.dict(os.environ, ON), mock.patch.object(self.fit, '_hidden', side_effect=lambda d, j, R, t: seen.append((R, t)) or real[0](d, j, R, t)), \
                mock.patch.object(self.fit, '_seen_through', side_effect=lambda d, R, t: seen.append((R, t)) or real[1](d, R, t)):
            r = self.fit.waiting_point(depth, joints, start, 0.)
        self.assertEqual((r['ok'], len(seen)), (True, 2))
        for R, t in seen:
            np.testing.assert_allclose(R, np.asarray(r['candidate'])[:3, :3], atol=1e-6)
            np.testing.assert_allclose(t, np.asarray(r['candidate'])[:3, 3], atol=1e-6)

    @classmethod
    def setUpClass(cls):
        from .inhand_calibration import load_calibration
        from .policy import cad_path
        root = str(Path(RUN) / 'wrist_root')
        c = next(x for x in json.loads((Path(RUN) / 'library.json').read_text())['candidates'] if x['id'] == LIB_ID)
        cal = load_calibration(Path(RUN) / 'inhand_calibration.json')
        cls.fit = wf.WristFit(root, cad_path(root, 'S15'), dict(X=cal['X'], cov=cal['cov']), np.linalg.inv(np.asarray(c['T_part_hand'], float)))
        cls.ref = json.loads((Path(STUDY) / 'out/t3b_run.json').read_text())
        cls.walk = json.loads((Path(STUDY) / 'out/u1_walkend.json').read_text())

    def frame(self, name):
        z = np.load(Path(STUDY) / 'tframes' / (name + '.npz'))
        return z['depth'], z['joints']

    def test_waiting_point_equals_the_reviewed_prototype(self):
        names = ['w%d__%s' % (s, x) for s in range(21, 27) for x in ('m2_n0', 'big1')] + list(REFUSED)
        with mock.patch.dict(os.environ, ON):
            self.assertFalse(any(self.ref[k]['r']['ok'] for k in REFUSED))
            for k in names:
                r, want = self.fit.waiting_point(*self.frame(self.ref[k]['frame']), self.ref[k]['last'], 0.), self.ref[k]['r']
                old = '; '.join(x for x in r['reason'].split('; ') if x not in GUARD)      # the guard is newer than the prototype
                self.assertEqual((r['ok'], old), (want['ok'], want['reason'].replace('since the last estimate', 'from the start pose')), k)
                if want['ok']:
                    np.testing.assert_array_equal(r['T_wrist_part'], want['T_wrist_part'])
                else:
                    self.assertIsNone(r['T_wrist_part'], k)
                for x in SAME_NUMBERS:              # every number a refusal is based on, not only the decision
                    self.assertEqual(r.get(x), want.get({'envelope_off_mm': 'env_mm', 'envelope_rot_deg': 'env_deg'}.get(x, x)), (k, x))

    def test_walk_end_where_the_old_call_refuses(self):
        self.assertFalse(self.walk['w22__ref']['old']['ok'])
        with mock.patch.dict(os.environ, ON):
            r = self.fit.walk_end(*self.frame('w22__ref'), 0.)
        self.assertEqual((r['ok'], r['start'], r['registrations']), (True, 'library pose', (1, 1)))
        np.testing.assert_array_equal(r['T_wrist_part'], self.walk['w22__ref']['first']['T_wrist_part'])

    def test_fallback_on_a_real_picture(self):
        real, n = self.fit._register, []

        def first_fails(*a):
            n.append(1)
            return dict(ok=False, reason='made to fail', T_wrist_part=None) if len(n) == 1 else real(*a)
        with mock.patch.dict(os.environ, ON), mock.patch.object(self.fit, '_register', first_fails):
            r = self.fit.walk_end(*self.frame('w22__ref'), 0.)
        self.assertEqual((r['ok'], r['first_reason'], r['registrations'][1], r['start'][:5]), (True, 'registration: made to fail', 7, 'seed '))
        np.testing.assert_allclose(r['T_wrist_part'], self.walk['w22__ref']['best']['T_wrist_part'], atol=5e-4)

    def test_covariance_limits(self):
        good = self.ref['w22__m2_n0']
        for cov, text in ((np.diag([1e-4] * 3 + [1e-9] * 3), 'gate: weak covariance'), (np.diag([1e-9] * 3 + [1e-2] * 3), 'gate: weak covariance')):
            with mock.patch.dict(os.environ, ON), mock.patch.object(self.fit, 'cal', dict(self.fit.cal, cov=cov)):
                self.assertEqual(self.fit.waiting_point(*self.frame(good['frame']), good['last'], 0.)['reason'], text)
        with mock.patch.dict(os.environ, ON), mock.patch.object(ih, 'extrinsic_covariance', return_value=np.full((6, 6), np.nan)):
            self.assertEqual(self.fit.waiting_point(*self.frame(good['frame']), good['last'], 0.)['reason'], 'gate: weak covariance')

    def test_empty_picture(self):
        with mock.patch.dict(os.environ, ON):
            self.assertEqual(self.fit.waiting_point(DEPTH, JOINTS, self.fit.prior, 0.)['reason'], 'no visible surface')

    def test_input_pose_is_not_changed(self):
        d, j = self.frame('w23__m2_n0')
        last = np.asarray(self.ref['w23__m2_n0']['last'], float)
        a, b, c = last.copy(), j.copy(), d.copy()
        with mock.patch.dict(os.environ, ON):
            self.fit.waiting_point(d, j, last, 0.)
        for x, y in ((a, last), (b, j), (c, d)):
            np.testing.assert_array_equal(x, y)


if __name__ == '__main__':
    unittest.main()
