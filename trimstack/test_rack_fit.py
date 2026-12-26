"""rack_fit (version 7f): bad inputs, equality with the frozen prototype on ten saved pictures, planted faults, and both sides of every limit.

The saved-picture tests need two folders and are SKIPPED if one of the variables is not set. No picture is committed.
  TRIM_WRIST_FIT_RUN  recorded run with wrist_root, library.json and inhand_calibration.json
  TRIM_RACK_FIT_DATA  folder with the eleven pictures, answers.jsonl (results of the frozen prototype for them) and SHA256SUMS
Without them only the input tests and the list of limits remain: skipped is not passed. As a start check run it as a program (python -m trimstack.test_rack_fit): then a skipped test gives exit code 1.
Two limits of the module are shown here: it does not notice a missing part, and it does not notice a wrong camera calibration.
"""
import ast
import hashlib
import json
import os
import re
import sys
import unittest
from pathlib import Path
from unittest import mock
import numpy as np
from scipy.spatial.transform import Rotation
from . import inhand as ih
from . import rack_fit as rf
from . import wrist_fit as wf

RUN, DATA = os.environ.get('TRIM_WRIST_FIT_RUN'), os.environ.get('TRIM_RACK_FIT_DATA')
LIB_ID = 'part1-83-66784-c80'
SUMS = '459ed236fdfabb909514beecafaec2c7084a88b37fb70116a9e903c74a5e2e87'        # sha256 of SHA256SUMS: a renewed list is noticed too
PROTOTYPE = '2a9eae862eebcfbecc2021e5742709905c27c7f9940533622785468a13de73f7'        # sha256 of the frozen 7f that made the stored answers
DEPTH, JOINTS, EYE = np.zeros((540, 960), np.float32), np.zeros(43), np.eye(4)
FRONT = np.array([.2257904, 0, 0])          # middle of the front end of the part, part frame
ACCEPTED = ('u9171__nom_0', 'u9171__big_1', 'u9173__nom_0', 'u9173__small_0', 'u9171__ok_wall+2_0')
LIMITS = 'u9171__ok_lean-16_1'              # accepted, and every measured value is above zero
REFUSED = {'u9171__wall+3_0': 'slot differs locally from the rack', 'u9173__shelf-3_0': 'slot differs locally from the rack', 'u9171__wallturn+0.5_0': 'slot face turned',
           'u9173__walllean-0.5_0': 'slot face turned', 'u9171__pitch+141moved_0': 'second solution; seen through; slot itself not seen'}


def _bare():
    return object.__new__(rf.Rack)


class TestInputs(unittest.TestCase):
    def test_the_limits_are_the_released_ones(self):
        """The saved pictures do not pin most of the numbers: many could be ten times as large and every picture would keep its answer."""
        self.assertEqual((rf.SECOND, rf.RES_MAX_MM, rf.UNEXPL_MAX, rf.MIN_DIR, rf.MOVE_MM, rf.MOVE_DEG), (1.25, 1.2, .45, 100, 50., 5.))
        self.assertEqual((rf.N_RAYS, rf.THROUGH_M, rf.THROUGH_OWN, rf.THROUGH_ALT), (3000, .010, .020, .020))
        self.assertEqual((rf.LOCAL_MM, rf.LOCAL_BAND, rf.LOCAL_CAP, rf.N_REST), (2.0, .010, 3000, 1000))
        self.assertEqual((rf.EDGE, rf.TOP, rf.CORNER, rf.STRIP, rf.SIDE, rf.DEEP), (.010, .005, .008, .003, .010, .55))
        self.assertEqual((rf.FACE_N, rf.FACE_DEPTH, rf.BOARD_N, rf.SLOPE_SE, rf.TURN_MAX, rf.OUT_MAX, rf.BEND_MAX, rf.AGREE_MAX), (30, .015, 300, .08, .25, .10, .6, .7))
        self.assertEqual((rf.STRIDE, rf.N_COARSE, rf.N_FULL, rf.KEEP, rf.T_OFF, rf.R_OFF, rf.FAR_OFF, rf.SAME_MM, rf.SAME_DEG, rf.CAP, rf.Z_FAR), (6, 400, 2000, 5, .020, 2.5, .040, 4., 1., .010, 2.5))
        self.assertEqual((rf.PITCH_Y, rf.ROWS_Z, rf.SLOT.tolist(), rf.TESTED), (.1412, (.286, .096), [0., -.2475, 1.17], ('D01',)))
        self.assertEqual(rf.LOCAL['D01'], (-.2475, {'shelf': ('target_row1_shelf', 2), 'far wall (divider D01)': ('target_divider_D01', 1), 'near wall (cheek)': ('target_cheek0_1', 1)}))

    def test_measure_goes_on_only_after_an_accepted_hand_fit(self):
        rack, T = _bare(), np.eye(4)
        rack.est = mock.Mock(_bad_input=wf.WristFit._bad_input)
        scaled, mirrored, mm = EYE.copy(), np.diag([1., 1., -1., 1.]), EYE.copy()
        scaled[:3, :3] *= 1.02
        mm[3, 3] = 1000.
        good = dict(ok=True, reason='accepted', T_wrist_part=T)
        with mock.patch.dict(os.environ, {wf.FLAG: '1'}), mock.patch.object(rf.Rack, 'estimate', return_value='answer') as e:
            def why(depth=DEPTH, joints=JOINTS, part=good, rack0=EYE, slot='D01'):
                r = rack.after_hand_fit(depth, joints, part, rack0, slot)
                self.assertEqual((r['ok'], r['rack_ok'], len(r)), (False, False, 3))
                return r['reason']
            rack.est.waiting_point.return_value = p = dict(ok=False, reason='weak CAD match', T_wrist_part=None)
            self.assertEqual(rack.measure(DEPTH, JOINTS, T, 0., EYE), (p, dict(ok=False, rack_ok=False, reason='hand fit refused: weak CAD match')))
            for part in (None, 'text', {}, dict(T_wrist_part=T)):
                self.assertEqual(why(part=part), 'hand fit refused: no answer')
            for bad in (np.eye(3), scaled, mirrored, mm, EYE * np.nan):
                self.assertEqual(why(part=dict(good, T_wrist_part=bad)), 'start pose invalid')
            self.assertEqual(why(part=dict(good, T_wrist_part=None)), 'no earlier estimate')
            for bad in (None, 'text', np.eye(3), scaled, mirrored, mm, EYE * np.nan):
                self.assertEqual(why(rack0=bad), 'expected rack pose invalid')
            for slot in ('D02', 'D99', None):
                self.assertEqual(why(slot=slot), 'slot not tested')
            for depth in (None, DEPTH[::2, ::2], DEPTH.astype(np.uint16)):
                self.assertEqual(why(depth=depth), 'depth image invalid')
            for joints in (None, JOINTS[:42], JOINTS * np.nan):
                self.assertEqual(why(joints=joints), 'joint values missing')
            with mock.patch.dict(os.environ, {wf.FLAG: '0'}):
                self.assertIn('is off', why())
            e.assert_not_called()
            rack.est.waiting_point.return_value = good
            self.assertEqual(rack.measure(DEPTH, JOINTS, T, .1, EYE), (good, 'answer'))
            self.assertIs(e.call_args.args[2], T)

    def test_missing_or_broken_inputs_are_refused(self):
        nan_j, nan_T = JOINTS.copy(), np.eye(4)
        nan_j[3], nan_T[0, 3] = np.nan, np.nan
        cases = [(j, EYE, EYE) for j in (None, JOINTS[:42], nan_j)] + [(JOINTS, T, EYE) for T in (None, np.eye(3), nan_T)] + [(JOINTS, EYE, T) for T in (None, np.eye(3), nan_T)]
        with mock.patch.object(rf.Rack, '_estimate', side_effect=AssertionError('called')):
            for j, T, T0 in cases:
                self.assertEqual(_bare().estimate(DEPTH, j, T, T0), dict(ok=False, rack_ok=False, reason='input missing'))

    def test_numerical_failure_is_a_refusal(self):
        for e in (np.linalg.LinAlgError, ValueError, FloatingPointError):
            with mock.patch.object(rf.Rack, '_estimate', side_effect=e('x')):
                r = _bare().estimate(DEPTH, JOINTS, EYE, EYE)
            self.assertEqual((r['ok'], r['rack_ok'], r['reason']), (False, False, 'numerical failure: ' + e.__name__))

    def test_no_other_module_of_the_package_uses_it(self):
        def users(planted=''):
            found = []
            for p in Path(rf.__file__).parent.glob('*.py'):
                if p.name in ('rack_fit.py', 'test_rack_fit.py', 'test_wrist_fit.py', 'run_b_rack.py', 'test_run_b_rack.py'): continue
                s = p.read_text()
                if p.name == 'test_run_b_start.py':              # its list of what every live module imports from outside the package has one entry for rack_fit; only this entry is taken out, inside this list and nowhere else
                    s += planted; listed = [ast.get_source_segment(s, x.value) for x in ast.walk(ast.parse(s)) if isinstance(x, ast.Assign) and getattr(x.targets[0], 'id', '') == 'LIVE_IMPORTS']
                    self.assertEqual(len(listed), 1); self.assertEqual(listed[0].count(' rack_fit: '), 1); s = s.replace(listed[0], listed[0].replace(' rack_fit: ', ' '))
                if re.search(r'\brack_fit\b', s): found.append(p.name)
            return found
        self.assertEqual(users(), [])
        for use in ('from . import rack_fit', 'import trimstack.rack_fit as x', 'from .rack_fit import Rack', "importlib.import_module('trimstack.rack_fit')", 'trimstack.rack_fit.Rack(1)', "LIST = 'rack_fit: numpy;'"):      # planted in memory: a use of it there is still found
            with self.subTest(use): self.assertEqual(users('\n' + use + '\n'), ['test_run_b_start.py'])


@unittest.skipUnless(RUN and DATA, 'saved pictures not tested: set TRIM_WRIST_FIT_RUN and TRIM_RACK_FIT_DATA')
class TestSavedPictures(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        env = mock.patch.dict(os.environ, {wf.FLAG: '1'})
        env.start()
        cls.addClassCleanup(env.stop)
        from .inhand_calibration import load_calibration
        from .policy import cad_path
        root, c = str(Path(RUN) / 'wrist_root'), load_calibration(Path(RUN) / 'inhand_calibration.json')
        lib = next(x for x in json.loads((Path(RUN) / 'library.json').read_text())['candidates'] if x['id'] == LIB_ID)
        cls.hand = wf.WristFit(root, cad_path(root, 'S15'), dict(X=c['X'], cov=c['cov']), np.linalg.inv(np.asarray(lib['T_part_hand'], float)))
        cls.rack = rf.Rack(cls.hand)
        listed = (Path(DATA) / 'SHA256SUMS').read_bytes()
        if hashlib.sha256(listed).hexdigest() != SUMS:
            raise RuntimeError('changed list of hashes')
        sums = dict(reversed(x.split()) for x in listed.decode().splitlines())
        names = (*ACCEPTED, *REFUSED, LIMITS)
        for f in ('answers.jsonl', *(n + '.npz' for n in names)):
            if hashlib.sha256((Path(DATA) / f).read_bytes()).hexdigest() != sums[f]:
                raise RuntimeError('changed file: ' + f)
        cls.frozen = {x['name']: x for x in map(json.loads, (Path(DATA) / 'answers.jsonl').read_text().splitlines())}
        if set(cls.frozen) != set(names) or {x['estimator'] for x in cls.frozen.values()} != {PROTOTYPE}:
            raise RuntimeError('the stored answers are not those of the frozen prototype')

    def picture(self, name):
        with np.load(Path(DATA) / (name + '.npz')) as z:
            return z['depth'], z['joints'], np.asarray(self.frozen[name]['part_pose']), z['expected']

    def change(self, a, b):
        """(into, side, up) in mm and degrees between two answers: part front in the slot"""
        A, B = (np.linalg.inv(np.asarray(x['T_part_slot'])) for x in (a, b))
        turn = Rotation.from_matrix(A[:3, :3].T @ B[:3, :3]).magnitude()
        return (A[:3, :3] @ FRONT + A[:3, 3] - B[:3, :3] @ FRONT - B[:3, 3]) * 1e3, float(np.degrees(turn))

    def assertSame(self, a, b, mm, deg, msg):
        d, g = self.change(a, b)
        self.assertLessEqual(np.abs(d).max(), mm, msg)
        self.assertLessEqual(g, deg, msg)

    @staticmethod
    def offset(mm=(0, 0, 0), deg=(0, 0, 0)):
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = Rotation.from_rotvec(np.radians(deg)).as_matrix(), np.asarray(mm) / 1e3
        return T

    def test_ten_pictures_equal_the_frozen_prototype_in_every_field(self):
        self.assertEqual(len({*ACCEPTED, *REFUSED}), 10)
        for name in (*ACCEPTED, *REFUSED):
            r = json.loads(json.dumps(self.rack.estimate(*self.picture(name)), default=float))
            self.assertEqual(r, self.frozen[name]['r'], name)
            self.assertEqual((r['ok'], r['reason']), (name in ACCEPTED, REFUSED.get(name, 'accepted')), name)

    def test_rack_5_mm_or_1_degree_away_from_the_expected_pose_changes_nothing(self):
        for name in ('u9171__nom_0', 'u9173__nom_0'):
            D, J, T, E = self.picture(name)
            ref = self.rack.estimate(D, J, T, E)
            for mm, deg in [(q * v, (0, 0, 0)) for v in np.eye(3) * 5 for q in (1, -1)] + [((0, 0, 0), v) for v in np.eye(3)]:
                r = self.rack.estimate(D, J, T, E @ self.offset(mm, deg))
                self.assertTrue(r['ok'], (name, mm, deg, r['reason']))
                self.assertSame(r, ref, .2, .05, (name, mm, deg))
                self.assertNotEqual(r['moved'], ref['moved'])

    def test_expected_pose_one_slot_or_one_row_off_is_refused(self):
        for name in ('u9171__nom_0', 'u9173__nom_0'):
            D, J, T, E = self.picture(name)
            for mm in ((0, 141.2, 0), (0, -141.2, 0), (0, 0, 96)):
                r = self.rack.estimate(D, J, T, E @ self.offset(mm))
                self.assertFalse(r['ok'], (name, mm))
                self.assertIn('second solution', r['reason'])

    def test_empty_picture(self):
        D, J, T, E = self.picture('u9171__nom_0')
        for d in (np.zeros_like(D), np.full_like(D, np.nan), np.full_like(D, .03)):
            self.assertEqual((r := self.rack.estimate(d, J, T, E))['reason'], 'rack not visible')
            self.assertFalse(r['ok'] or r['rack_ok'])

    def test_too_few_points(self):
        D, J, T, E = self.picture('u9171__nom_0')
        P, x = self.rack.points(D, J, T)
        few = P[::len(P) // 300]
        self.assertTrue(200 < len(few) < 500)
        with mock.patch.object(rf.Rack, 'points', return_value=(few, x)):
            self.assertEqual(self.rack.estimate(D, J, T, E)['reason'], 'rack not visible')

    def without_part(self, D, T, T_cam_rack):
        """The picture without the part: pixels within 10 mm of its surface get the depth of the rack behind them, or no depth."""
        I, X = ih.intrinsics(D.shape), self.hand.cal['X']
        v, u = np.mgrid[0:D.shape[0], 0:D.shape[1]].reshape(2, -1)
        z = np.nan_to_num(D[v, u].astype(float))
        ray = np.column_stack([(u - I[0, 2]) / I[0, 0], (v - I[1, 2]) / I[1, 1], np.ones(len(u))])
        L = ((ray * z[:, None]) @ X[:3, :3].T + X[:3, 3] - T[:3, 3]) @ T[:3, :3]
        k = np.nonzero((z > .06) & (np.linalg.norm(L, axis=1) < self.hand.radius + .01))[0]
        k = k[self.hand.tree.query(L[k], distance_upper_bound=.01)[0] <= .01]
        R, t = np.asarray(T_cam_rack)[:3, :3], np.asarray(T_cam_rack)[:3, 3]
        best = np.full(len(k), np.inf)
        for Rg, c, s in zip(self.rack.BR, self.rack.BC, self.rack.BS):
            o, d = (-t @ R - c) @ Rg, ray[k] @ R @ Rg
            d = np.where(np.abs(d) < 1e-9, 1e-9, d)
            a, b = (-s - o) / d, (s - o) / d
            near, far = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
            hit = (near < far) & (near > 0) & (near < best)
            best[hit] = near[hit]
        out = D.copy()
        out[v[k], u[k]] = np.where(np.isfinite(best), best, 0.)
        self.assertGreater(len(k), 20000)
        return out

    def test_missing_part_is_refused_by_the_hand_fit_and_NOT_by_the_rack_fit(self):
        for name in ('u9171__nom_0', 'u9173__nom_0'):
            D, J, T, E = self.picture(name)
            empty_hand = self.without_part(D, T, self.rack.estimate(D, J, T, E)['T_cam_rack'])
            p = self.hand.waiting_point(empty_hand, J, T, 0.)
            self.assertFalse(p['ok'], name)
            self.assertIsNone(p['T_wrist_part'])
            self.assertEqual(self.rack.estimate(empty_hand, J, p['T_wrist_part'], E)['reason'], 'input missing')        # the order of the flow: no part pose, no rack fit
            self.assertTrue(self.rack.estimate(empty_hand, J, T, E)['ok'], 'known limit: with an old part pose it accepts')

    def test_wrong_camera_calibration_cancels_and_is_NOT_noticed(self):
        for name in ('u9171__nom_0', 'u9173__nom_0'):
            D, J, T, E = self.picture(name)
            ref = self.rack.estimate(D, J, T, E)
            for mm, deg in (((5, 0, 0), (0, 0, 0)), ((0, 5, 0), (0, 0, 0)), ((0, 0, 5), (0, 0, 0)), ((0, 0, 0), (1, 0, 0)), ((0, 0, 0), (0, 1, 0)), ((5, 5, 5), (1, 1, 1))):
                O = self.offset(mm, deg)
                with mock.patch.dict(self.hand.cal, X=self.hand.cal['X'] @ O):
                    p = self.hand.waiting_point(D, J, T, 0.)
                    self.assertTrue(p['ok'], (name, mm, deg, p['reason']))
                    r = self.rack.estimate(D, J, p['T_wrist_part'], np.linalg.inv(O) @ E)
                self.assertTrue(r['ok'], (name, mm, deg, r['reason']))
                self.assertSame(r, ref, .5, .1, (name, mm, deg))
                moved = np.asarray(p['T_wrist_part'])[:3, :3] @ FRONT + np.asarray(p['T_wrist_part'])[:3, 3] - T[:3, :3] @ FRONT - T[:3, 3]
                self.assertGreater(np.linalg.norm(moved) * 1e3, 2., 'the part pose at the wrist IS wrong by the calibration error')

    def test_error_of_the_part_pose_goes_one_to_one_into_the_answer(self):
        D, J, T, E = self.picture('u9171__nom_0')
        d, g = self.change(self.rack.estimate(D, J, T @ self.offset((0, 3, 0)), E), self.rack.estimate(D, J, T, E))
        self.assertAlmostEqual(float(np.linalg.norm(d)), 3., delta=.05)
        self.assertLess(g, .01)

    def test_both_sides_of_every_limit(self):
        """One picture, one limit moved to 5 % above and below the measured value: only that reason may appear."""
        D, J, T, E = self.picture(LIMITS)
        ref = self.rack.estimate(D, J, T, E)
        self.assertEqual(ref['reason'], 'accepted')
        shelf, faces = ref['local']['shelf'], [x for x in ref['local'].values() if x['mm'] is not None]

        def top(*keys):
            return max(abs(x.get(k) or 0.) for x in faces for k in keys)
        plane = 'slot face not one plane'
        cases = [('RES_MAX_MM', ref['residual_mm'], 1, 'residual too large'), ('UNEXPL_MAX', ref['unexplained'], 1, 'too much unexplained'),
                 ('THROUGH_OWN', ref['through'], 1, 'seen through'), ('MOVE_MM', ref['moved'][0], 1, 'too far from the expected pose'),
                 ('MOVE_DEG', ref['moved'][1], 1, 'too far from the expected pose'), ('MIN_DIR', min(ref['directions']), -1, 'a direction is not seen'),
                 ('LOCAL_MM', top('mm'), 1, 'slot differs locally from the rack'),
                 ('TURN_MAX', top('turn', 'lean'), 1, 'slot face turned'), ('OUT_MAX', top('off'), 1, plane), ('BEND_MAX', abs(shelf['bend']), 1, plane),
                 ('AGREE_MAX', abs(shelf['agree']), 1, 'shelf readings disagree')]
        for name, value, side, why in cases:
            self.assertGreater(value, 0., name)
            for factor, reason in ((1 + .05 * side, 'accepted'), (1 - .05 * side, why)):
                with mock.patch.object(rf, name, value * factor):
                    r = self.rack.estimate(D, J, T, E)
                self.assertEqual((r['ok'], r['reason']), (reason == 'accepted', reason), name)

    def test_a_bend_that_is_not_measured_says_why(self):
        """Too few points of the board, or a slope that is not certain: the fit is accepted as before, and the record of the rack check names the reason (run_b_rack.bend_of)."""
        D, J, T, E = self.picture(LIMITS); ref = self.rack.estimate(D, J, T, E); shelf = ref['local']['shelf']; n = shelf['n_board']; from .run_b_rack import bend_of as tell
        self.assertEqual(ref['reason'], 'accepted'); self.assertEqual(tell(ref), dict(measured=True, mm=shelf['bend'], limit_mm=rf.BEND_MAX))
        plain = rf.Rack.plane; coarse = lambda v, x, y, at=None: dict(plain(v, x, y, at), **({} if at is None else dict(ey=9.)))      # only the board is asked with a point
        for patch, why in ((mock.patch.object(rf, 'BOARD_N', n + 1), 'too few points beside the slot: %d, %d needed' % (n, n + 1)), (mock.patch.object(rf.Rack, 'plane', staticmethod(coarse)), 'slope of the board not certain')):
            with patch: r = self.rack.estimate(D, J, T, E); said = tell(r)      # both under the planted limit
            with self.subTest(why): self.assertEqual((r['ok'], r['reason'], said), (True, 'accepted', dict(measured=False, why=why))); self.assertNotIn('bend', r['local']['shelf']); self.assertEqual((r['T_part_slot'], r['slot_shift_mm']), (ref['T_part_slot'], ref['slot_shift_mm']))
        with mock.patch.object(rf, 'BOARD_N', n): self.assertTrue(tell(self.rack.estimate(D, J, T, E))['measured'])
        self.assertEqual(tell(dict(ok=False, rack_ok=False, reason='rack not visible')), dict(measured=False, why='no reading of the shelf: rack not visible'))

    def test_second_pose_is_ruled_out_by_the_points_or_by_free_space(self):
        D, J, T, E = self.picture(LIMITS)
        ratio = self.rack.estimate(D, J, T, E)['ratio_points']
        for factor, through, reason in ((.95, 9., 'accepted'), (1.05, 9., 'second solution'), (1.05, rf.THROUGH_ALT, 'accepted')):      # through 9: free space rules nothing out
            with mock.patch.object(rf, 'SECOND', ratio * factor), mock.patch.object(rf, 'THROUGH_ALT', through):
                self.assertEqual(self.rack.estimate(D, J, T, E)['reason'], reason, (factor, through))

    def test_a_better_second_pose_is_never_ruled_out_by_free_space(self):
        name = 'u9171__pitch+141moved_0'         # rack one slot off: the true pose fits better than the chosen one, and more than THROUGH_ALT of its rays are seen through
        r = self.rack.estimate(*self.picture(name))
        self.assertTrue(any(x[2] < 1. and x[3] >= rf.THROUGH_ALT for x in r['second']))
        self.assertFalse(any(1. <= x[2] < rf.SECOND and 0. <= x[3] < rf.THROUGH_ALT for x in r['second']))      # nothing else can give the refusal
        self.assertLess(r['ratio'], 1.)
        self.assertIn('second solution', r['reason'])

    def test_a_slot_that_was_not_read_is_never_accepted(self):
        D, J, T, E = self.picture(LIMITS)
        for name, value in (('FACE_N', 10 ** 6), ('FACE_DEPTH', 9.), ('SLOPE_SE', 0.)):
            with mock.patch.object(rf, name, value):
                r = self.rack.estimate(D, J, T, E)
            self.assertEqual((r['ok'], r['rack_ok'], r['slot'], r['reason']), (False, True, 'rack only', 'slot itself not seen'), name)

    def test_wall_and_shelf_must_both_be_read(self):
        D, J, T, E = self.picture(LIMITS)
        wall, shelf = rf.Rack.read_wall, rf.Rack.read_shelf

        def no_wall(rack, *a):
            return dict(wall(rack, *a), mm=None)

        def no_shelf(rack, *a):
            return dict(shelf(rack, *a), mm=None)
        for name, f in (('read_wall', no_wall), ('read_shelf', no_shelf)):
            with mock.patch.object(rf.Rack, name, f):
                r = self.rack.estimate(D, J, T, E)
            self.assertEqual((r['ok'], r['rack_ok'], r['slot']), (False, True, 'rack only'), name)
            self.assertIn('slot itself not seen', r['reason'], name)

    def test_near_wall_is_checked_like_the_far_one_when_it_is_seen(self):
        D, J, T, E = self.picture(LIMITS)
        read = rf.Rack.read_wall

        def near(value):
            def f(rack, *a):
                x = read(rack, *a)
                if a[5] == 'target_cheek0_1':
                    self.assertIsNone(x['mm'])                                   # never seen in a stored picture: the value is set here
                    x = dict(x, mm=value, normal=[0., -1., 0.], turn=0., lean=0., off=0.)
                return x
            return f
        for value, reason in ((1.9, 'accepted'), (-1.9, 'accepted'), (2.1, 'slot differs locally from the rack'), (-2.1, 'slot differs locally from the rack')):
            with mock.patch.object(rf.Rack, 'read_wall', near(value)):
                self.assertEqual(self.rack.estimate(D, J, T, E)['reason'], reason, value)

    def test_measure_gives_the_same_as_both_fits_one_after_the_other(self):
        D, J, T, E = self.picture('u9171__nom_0')
        part, rack = self.rack.measure(D, J, T, 0., E)
        self.assertTrue(part['ok'] and rack['ok'])
        self.assertEqual(json.dumps(rack, default=float), json.dumps(self.rack.estimate(D, J, self.hand.waiting_point(D, J, T, 0.)['T_wrist_part'], E), default=float))
        for d in (None, D[::2, ::2], D[:, 8:], (D * 1000).astype(np.uint16)):
            part, rack = self.rack.measure(d, J, T, 0., E)
            self.assertEqual(rack['reason'], 'hand fit refused: depth image invalid')
        self.assertFalse(self.rack.measure(D, J, T, 60., E)[1]['ok'])

    def test_order_of_calls_does_not_matter(self):
        a, b = self.picture('u9171__nom_0'), self.picture('u9173__shelf-3_0')
        first = json.dumps(self.rack.estimate(*a), default=float)
        self.rack.estimate(*b)
        self.assertEqual(json.dumps(self.rack.estimate(*a), default=float), first)

    def test_inputs_are_not_changed(self):
        a = self.picture('u9171__nom_0')
        b = [x.copy() for x in a]
        self.rack.estimate(*a)
        for x, y in zip(a, b):
            np.testing.assert_array_equal(x, y)


if __name__ == '__main__':
    result = unittest.main(exit=False).result
    sys.exit(0 if result.wasSuccessful() and not result.skipped else 1)
