"""slot_release: table, tolerance box and choice (always run), and the release after the walk 25 example (planning data; needs TRIM_ROOT and
SLOT_PLAN_EXAMPLE, see test_slot_plan; what is missing is named). Run: python -B -m trimstack.test_slot_release"""
import itertools
import os
import unittest

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from . import arm_fk
from . import slot_plan as SP
from . import slot_release as SR

KEY = ('part_S15', 'D01'); ZERO = SR.table(*KEY)['zero']; YAW, ROLL = ZERO['yaw'], ZERO['roll']
ROOT, EXAMPLE = os.environ.get('TRIM_ROOT', ''), os.environ.get('SLOT_PLAN_EXAMPLE', '')
MISSING = [n for n, ok in (('TRIM_ROOT (design files)', os.path.isfile(os.path.join(ROOT, 'approach.xml'))), ('SLOT_PLAN_EXAMPLE (walk 25 example, npz)', os.path.isfile(EXAMPLE))) if not ok]


class Table(unittest.TestCase):
    def test_runs_are_reproduced(self):
        for (turn, side, roll), mm in {(-1.5, 5, 0): 34.35, (-1, 3, 0): 30.96, (-1, 3, 1.5): 29.26, (-2, 7, -1.5): 32.56, (-2, 9, 0): 33.05, (-1.5, 9, -1): 38.98}.items():      # single runs, written out
            self.assertAlmostEqual(SR.free_width(*KEY, YAW + turn, side, ROLL + roll), mm, 6)
        for (turn, side), mm in {(-2, 6): 35.93, (-2, 8): 33.63, (-1.75, 5): 35.15, (-1.75, 7): 36.90}.items():                                                              # runs between the cells
            self.assertLessEqual(abs(SR.free_width(*KEY, YAW + turn, side, ROLL) - mm), SR.table(*KEY)['interp_mm'])

    def test_nothing_outside_the_runs(self):
        ok = dict(part='part_S15', slot='D01', yaw=YAW - 1.5, side=5.0, roll=0.0); SR.free_width(**ok)
        for kw in (dict(yaw=YAW), dict(yaw=YAW - 2.01), dict(yaw=YAW - 0.99), dict(side=2.99), dict(side=9.01), dict(roll=ROLL - 1.51), dict(roll=ROLL + 1.51), dict(yaw=float('nan')), dict(roll=float('nan')), dict(part='part_S14'), dict(slot='D02')):
            self.assertRaises(SR.NoSettlingData, SR.free_width, **dict(ok, **kw))
        for kw in (dict(side=4.9), dict(side=7.1), dict(yaw=YAW - 1.4), dict(roll=0.7)):                         # the pose lies inside, its tolerance box does not
            SR.free_width(**dict(ok, **kw)); self.assertRaises(SR.NoSettlingData, SR.worst, **dict(ok, **kw))

    def test_worst_case_of_the_whole_box(self):
        rng = np.random.default_rng(3)
        for side, roll in ((5, 0.0), (5, ROLL), (7, 0.0), (6.3, -1.2), (7, -1.3)):
            w, at = SR.worst(*KEY, YAW - 1.5, side, roll); X = np.array([YAW - 1.5, side, roll]) + rng.uniform(-1, 1, (4000, 3)) * [0.5, 2.0, 0.5]; v = [SR.free_width(*KEY, *x) for x in X]
            corners = [SR.free_width(*KEY, YAW - 1.5 + a, side + b, roll + c) for a, b, c in itertools.product((-0.5, 0.5), (-2, 2), (-0.5, 0.5))]
            self.assertLessEqual(w, min(v) + 1e-9); self.assertLessEqual(w, min(corners) + 1e-9); self.assertLess(min(v) - w, 0.6); self.assertAlmostEqual(SR.free_width(*KEY, *at), w, 9)
        w, at = SR.worst(*KEY, YAW - 1.5, 5, ROLL + 0.5, dict(yaw=0.5, side=2.0, roll=0.5)); self.assertAlmostEqual(w, 29.93, 6); np.testing.assert_allclose(at, [YAW - 1, 3, ROLL + 1])

    def test_both_limits(self):
        a = dict(part='part_S15', slot='D01', yaw=YAW - 1.5, side=5.0); j = SR.judge(roll=0.0, **a); self.assertTrue(j['ok']); self.assertAlmostEqual(j['expected_mm'], 33.83, 2); self.assertAlmostEqual(j['worst_mm'], 30.04, 2)
        self.assertEqual((SR.POSE_MIN, SR.BOX_MIN, SR.BOX), (31.5, 29.9, dict(yaw=0.5, side=2.0, roll=0.5)))
        for kw, value, limit in ((dict(box_min=31.0), j['worst_mm'], 31.0), (dict(pose_min=34.0), j['expected_mm'], 34.0)):
            b = SR.judge(roll=0.0, **a, **kw); self.assertFalse(b['ok']); self.assertEqual(b['refusal'][:2], (value, limit))
        b = SR.judge(roll=0.6, **a); self.assertFalse(b['ok']); self.assertEqual(b['refusal'][1], SR.BOX_MIN)        # top further towards the leaning wall

    def test_choice(self):
        gap = lambda yaw, side: 27.0 - side; c = lambda need, roll=0.0, **k: SR.choose(*KEY, roll, gap, need, **k)
        for need, side in ((0.0, 7.0), (20.0, 7.0), (20.4, 6.5), (22.0, 5.0)):                                       # the largest worst case that the drift rule allows
            r = c(need); self.assertIsNone(r['rule']); self.assertAlmostEqual(r['side_mm'], side); self.assertGreaterEqual(r['wall_gap_mm'], need); self.assertAlmostEqual(r['yaw_deg'], YAW - 1.5)
        for r, rule, text in ((c(22.1), 'wall gap at the release', 'drift rule'), (c(0.0, roll=2.0), 'free width', 'no settling data'), (c(0.0, roll=float('nan')), 'free width', 'no settling data'), (c(22.0, roll=0.6), 'free width', 'tolerance box'), (c(0.0, pose_min=40.0), 'free width', 'the pose itself')):
            self.assertFalse(r['ok']); self.assertEqual(r['rule'], rule); self.assertIn(text, r['refusal'][2])

    def test_signs(self):
        up = np.array([0, 0.1, 0]); T = np.eye(4); T[:3, :3] = Rot.from_euler('ZYX', [0.5, 0.3, 1.0], degrees=True).as_matrix() @ SP.R_LEVEL; T[1, 3] = SR.origin_y(*KEY, 7.0)
        np.testing.assert_allclose(SR.pose_of(*KEY, T, SP.R_LEVEL), [0.5, 7.0, 1.0], atol=1e-9); self.assertLess((T[:3, :3] @ up)[1], 0); self.assertLess(SR.origin_y(*KEY, 7.0), SR.origin_y(*KEY, 3.0))      # D01 stands at the side of -y


@unittest.skipIf(MISSING, 'release after the walk 25 example skipped, missing: ' + ', '.join(MISSING))
class Release(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        X = dict(np.load(EXAMPLE)); post = dict(zip([str(n) for n in X['posture_names']], [float(v) for v in X['posture0']])); cls.geo = SP.Geometry(arm_fk.build_arm_model_from_design(ROOT), ('right_hand_thumb_2_link', 'right_hand_middle_1_link', 'right_hand_index_1_link'))
        q = np.r_[X['q_start'], post[SP.LEAN]]; cls.call = staticmethod(lambda **k: SP.plan_nominal(cls.geo, q, post, X['pelvis_pos0'], X['pelvis_quat0'], X['W0'], **dict(dict(row0_s=1.0, slot_s=0.5, picture_s=1.5, still_s=1.0), **k))['path']); cls.r = cls.call()

    def test_pose_at_the_end_of_the_lowering(self):
        r, o = self.r, self.r['release']; g = o['goal']; po = SP.post_at(r['row_posture'], -1); base = SP.rigid(SP.quat_R(r['pelvis_quat']), r['pelvis_pos']); p, R, _ = self.geo.fk(o['q'][[0, -1]], po, base); T0, T1 = (SP.rigid(R[i], p[i]) @ r['W'] for i in (0, 1)); self.assertTrue(o['ok'])
        np.testing.assert_array_equal(o['q'][0], r['q'][-1]); np.testing.assert_allclose(T1[:3, 3], g['T'][:3, 3], atol=2e-4); np.testing.assert_allclose(SR.pose_of(*KEY, T1, SP.R_LEVEL), [g['yaw_deg'], g['side_mm'], g['roll_deg']], atol=0.05)
        P = self.geo.part_points() @ T1[:3, :3].T + T1[:3, 3]; self.assertAlmostEqual(P[:, 2].min(), 1.030, 3); self.assertAlmostEqual(T0[0, 3], T1[0, 3], 3); self.assertAlmostEqual(1e3 * (P[:, 1].min() - (-0.2475 - 0.0675)), g['wall_gap_mm'], 0)
        self.assertAlmostEqual(g['t_shelf_s'], 1.0 + (len(r['q']) - 1 - r['go_row']) * 0.01 + 3.0, 6); self.assertAlmostEqual(g['gap_need_mm'], 5 + 2 * g['t_shelf_s'], 9); self.assertGreaterEqual(g['wall_gap_mm'], g['gap_need_mm'])
        SP.set_row(self.geo, o['q'][-1], po, r['pelvis_pos'], r['pelvis_quat'], T1); d = 1e3 * self.geo.dist(self.geo.part, [self.geo.m.geom('target_divider_D01').id])[0]; self.assertAlmostEqual(d, g['wall_gap_mm'], 0)      # exact shapes
        v = np.diff(o['q'], axis=0) / 0.01; self.assertLess(np.abs(v).max(), 0.85); self.assertLess(np.abs(np.diff(np.vstack([0 * v[:1], v, 0 * v[:1]]), axis=0)).max() / 0.01, 0.80)

    def test_measured_roll_is_kept(self):
        r = self.r; base = SP.rigid(SP.quat_R(r['pelvis_quat']), r['pelvis_pos']); p, R, _ = self.geo.fk(r['q'][-1], SP.post_at(r['row_posture'], -1), base); T = SP.rigid(R[0], p[0]) @ r['W']
        for roll, ok in ((-0.4, True), (0.5, True), (2.0, False)):
            X = T.copy(); X[:3, :3] = Rot.from_euler('x', roll, degrees=True).as_matrix() @ T[:3, :3]; o = SP.release(self.geo, r, 7.0, T_part=X); self.assertEqual(o['ok'], ok, o['rule']); self.assertAlmostEqual(o['goal']['roll_deg'], roll, 1)
            if ok:
                self.assertAlmostEqual(SR.pose_of(*KEY, o['goal']['T'], SP.R_LEVEL)[2], roll, 1)
        self.assertEqual((o['rule'], o['detail'][:16]), ('free width', 'no settling data'))

    def test_refusals_by_name(self):
        for t, kw, rule in ((7.0, dict(box_min=32.5), 'free width'), (7.0, dict(pose_min=37.0), 'free width'), (11.0, {}, 'wall gap at the release')):
            o = SP.release(self.geo, self.r, t, **kw); self.assertEqual((o['ok'], o['rule'], o['pair']), (False, rule, ('part_S15', 'target_divider_D01')))
        for rule, name in ((dict(box_min=32.5), 'free width'), (dict(wait_s=1.0), 'missing input'), (3, 'missing input')):
            with self.assertRaises(SP.PathRefusal) as c:
                SP._released(self.geo, self.r, 4.0, 1.0, rule)
            self.assertEqual(c.exception.rule, name)
        with self.assertRaises(SP.PathRefusal) as c:                                                   # a longer standstill counts
            SP._released(self.geo, self.r, 4.0, 6.0, {})
        self.assertEqual(c.exception.rule, 'wall gap at the release'); self.assertIsNone(SP._released(self.geo, self.r, 4.0, 1.0, None))


if __name__ == '__main__':
    unittest.main()
