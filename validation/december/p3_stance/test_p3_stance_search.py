"""Unit tests for the part3 stance search helpers (development; gate pending).
The model tests need the design tree (trimstack.job.ROOT); they skip without it. No workstation paths.
Run: python -B -m unittest validation/december/p3_stance/test_p3_stance_search.py
"""
import sys
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import p3_stance_search as P  # noqa: E402


class StanceQpos(unittest.TestCase):
    def test_shift_and_yaw(self):
        q = np.zeros(50)
        q[3] = 1.
        out = P.stance_qpos(q, -.1, .2, 30.)
        self.assertAlmostEqual(out[0], -.1)
        self.assertAlmostEqual(out[1], .2)
        yaw = Rot.from_quat(np.roll(out[3:7], -1)).as_euler('ZYX', degrees=True)[0]
        self.assertAlmostEqual(yaw, 30., places=6)
        self.assertTrue(np.array_equal(out[7:], q[7:]))


class _Slab:
    """Stand-in PartSDF: surface samples on the plane z = 0; 'inside' is z < 0 (a wall face)."""
    SIGN_M = .015

    def __init__(self):
        from scipy.spatial import cKDTree
        g = np.linspace(-.05, .05, 41)
        self.V = np.array([[x, y, 0.] for x in g for y in g])
        self.tree = cKDTree(self.V)
        self.lo, self.hi = np.array([-.1, -.1, -.1]), np.array([.1, .1, .1])

    def inside(self, p):
        return p[2] < 0


class SignedMin(unittest.TestCase):
    def test_signs_a_point_beyond_the_four_nearest(self):
        part = _Slab()
        outside = np.array([[0, 0, 1e-4], [0, 0, 2e-4], [0, 0, 3e-4], [0, 0, 4e-4]])
        pts = np.vstack([outside, [[0, 0, -8e-4]]])
        self.assertGreater(P.signed_min(part, pts, check=4), 0)     # the old behaviour: unsigned, passes
        self.assertLess(P.signed_min(part, pts), 0)                  # every point under SIGN_M is tested

    def test_far_and_out_of_box(self):
        part = _Slab()
        self.assertAlmostEqual(P.signed_min(part, np.array([[0, 0, .05]])), .05)
        self.assertEqual(P.signed_min(part, np.array([[1., 0, 0]])), np.inf)


def _root():
    try:
        from trimstack.job import ROOT
    except Exception:
        return None
    return ROOT if (Path(ROOT) / 'approach.xml').exists() else None


@unittest.skipUnless(_root(), 'needs the design tree')
class Model(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import trimstack.motion as M
        cls.M = M
        cls.root = _root()
        cls.arm = M._Arm(cls.root)

    def test_design_heights_keep_slot_base(self):
        for slot in ('S25', 'S28'):
            for z in (0.6719, 0.6217):
                q, extrap = P.stance_at_height(self.root, slot, z)
                self.assertFalse(extrap)
                self.assertAlmostEqual(q[2], z, places=3)
                self.assertTrue(np.allclose(q[:2], self.M.dock_qpos(self.root, slot)[:2]))

    def test_solve10_reaches_own_fk_and_respects_waist_limits(self):
        q = self.M.dock_qpos(self.root, 'S25')
        t = q.copy()
        t[36:43] += np.array([.2, -.1, .1, .2, .1, -.1, .1])
        t[19:22] = [.3, .2, .3]
        d = self.arm.d
        d.qpos[:] = t
        import mujoco as mj
        mj.mj_kinematics(self.arm.m, d)
        p, R = d.xpos[self.arm.hand].copy(), d.xmat[self.arm.hand].reshape(3, 3).copy()
        sol = P.solve10(self.arm, q, p, R)
        d.qpos[:] = sol
        mj.mj_kinematics(self.arm.m, d)
        self.assertLess(np.linalg.norm(d.xpos[self.arm.hand] - p), 1e-3)
        lo, hi = P.limits(self.arm.m, P.WAIST_Q, P.WAIST_MARGIN_RAD)
        self.assertTrue(np.all(sol[19:22] >= lo - 1e-9) and np.all(sol[19:22] <= hi + 1e-9))

    def test_reach_radius_bounds_samples(self):
        import mujoco as mj
        q = self.M.dock_qpos(self.root, 'S25')
        r = P.reach_radius(self.arm, q, n=300)
        lo, hi = self.arm.ranges
        rng = np.random.default_rng(1)
        sh = self.arm.m.body('right_shoulder_pitch_link').id
        d = self.arm.d
        for a in lo + (hi - lo) * rng.uniform(size=(300, 7)):
            d.qpos[:] = q
            d.qpos[36:43] = a
            mj.mj_kinematics(self.arm.m, d)
            self.assertLessEqual(np.linalg.norm(d.xpos[self.arm.hand] - d.xpos[sh]), r + 1e-6)


class ApproachFamily(unittest.TestCase):
    """Pure geometry of the approach family (no simulator)."""

    def test_variant_count_and_order(self):
        v = P.family_variants()
        self.assertEqual(len(v), 11)
        self.assertEqual([x['tilt'] for x in v[:3]], [0., 0., 0.])
        self.assertTrue(all(x['tilt'] == P.CONE_TILT_DEG and x['seg'] == 1 and x['L'] == P.TILT_L_M for x in v[3:7]))
        self.assertTrue(all(x['tilt'] == P.CONE_TILT_DEG and x['seg'] == 2 and x['L'] == P.TILT_L_M for x in v[7:]))

    def test_cone_direction_tilt_and_azimuth(self):
        d = np.array([0., 0., -1.])
        for az in P.AZIMUTHS_DEG:
            u = P.cone_dir(d, az, P.CONE_TILT_DEG)
            self.assertAlmostEqual(float(np.linalg.norm(u)), 1., places=9)
            self.assertAlmostEqual(float(np.degrees(np.arccos(np.clip(u @ d, -1, 1)))), P.CONE_TILT_DEG, places=6)
        xs = {az: P.cone_dir(d, az, P.CONE_TILT_DEG)[0] for az in P.AZIMUTHS_DEG}
        self.assertEqual(min(xs, key=xs.get), 0)           # azimuth 0 is the cone direction closest to world -x

    def test_pre_points_end_at_the_pregrasp(self):
        H = np.array([.5, .1, .7])
        d = np.array([1., 0., 0.])
        for v in P.family_variants():
            pts = P.pre_points(H, d, v)
            self.assertEqual(len(pts), 8)
            self.assertTrue(np.all(np.linalg.norm(pts - H, axis=1) <= v['L'] + 1e-12))
            if v['tilt'] == 0:
                pre = H + v['L'] * d
            elif v['seg'] == 1:
                pre = H + v['L'] * P.cone_dir(d, v['az'], v['tilt'])
            else:
                pre = H + v['L'] / 2 * d + v['L'] / 2 * P.cone_dir(d, v['az'], v['tilt'])
            np.testing.assert_allclose(pts[-1], pre, atol=1e-12)

    def test_two_segment_final_move_is_along_d(self):
        H = np.zeros(3)
        d = np.array([0., 0., 1.])
        for az in P.AZIMUTHS_DEG:
            pts = np.asarray(P.pre_points(H, d, dict(L=.04, tilt=P.CONE_TILT_DEG, az=az, seg=2)))
            step = pts[0] - H                  # the first step outward from the grasp: the final move inward
            self.assertAlmostEqual(float(np.linalg.norm(np.cross(step / np.linalg.norm(step), d))), 0., places=9)

    def test_straight_variant_is_the_candidate_axis(self):
        H = np.zeros(3)
        d = np.array([0., 0., 1.])
        pts = P.pre_points(H, d, dict(L=.04, tilt=0., az=None, seg=1))
        np.testing.assert_allclose(pts[-1], [0, 0, .04], atol=1e-12)
        self.assertTrue(np.all(np.diff(np.asarray(pts)[:, 2]) > 0))    # outward, monotone

    def test_tail_failure_classes(self):
        self.assertEqual(P.tail_stage({'failure': 'approach: rack or self collision: source_row6_shelf'}),
                         'approach / rack or self collision : source_row6_shelf')
        self.assertEqual(P.tail_stage({'failure': 'robot-part 5.0 mm; hand-rack -1.2 mm'}), 'clearance / robot-part')
        self.assertEqual(P.tail_stage({'failure': 'withdraw: wrist IK (arm, then arm + waist)'}),
                         'withdraw / wrist IK (arm, then arm + waist)')


@unittest.skipUnless(_root(), 'needs the design tree')
class BoxGate(unittest.TestCase):
    """Amendment A2: the triangle-box gate in signed_min_gated is exact (no change in the returned value)."""

    @classmethod
    def setUpClass(cls):
        import json
        from trimstack.shelf_regrasp import PartSDF
        root = _root()
        scene = json.loads((Path(root) / 'scene.json').read_text())
        part = next(p for p in scene['parts'] if p['id'] == 'part3')
        cls.part = PartSDF(Path(root) / part['visual'])
        cls.lo, cls.hi = cls.part.tmin.min(0), cls.part.tmax.max(0)

    def _face_points(self, n, inward, rng):
        """Points on random triangles, moved by `inward` metres toward the part's centroid (near-surface, inside)."""
        part = self.part
        k = rng.integers(0, len(part.v0), size=n)
        u, v = rng.uniform(size=n), rng.uniform(size=n)
        flip = u + v > 1
        u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
        pts = part.v0[k] + u[:, None] * part.e1[k] + v[:, None] * part.e2[k]
        c = part.V.mean(0)
        return pts + inward * (c - pts) / np.linalg.norm(c - pts, axis=1)[:, None]

    def test_outside_the_triangle_box_is_outside_the_part(self):
        rng = np.random.default_rng(2)
        ext = 0.02                                        # a 2 cm shell around the box
        pts = rng.uniform(self.lo - ext, self.hi + ext, size=(4000, 3))
        out = pts[np.any((pts < self.lo) | (pts > self.hi), axis=1)]
        self.assertGreater(len(out), 1000)
        self.assertFalse(any(self.part.inside(p) for p in out[:60]))

    def test_near_face_points_gated_equals_ungated(self):
        rng = np.random.default_rng(3)
        for inward in (2e-4, 5e-4, 1e-3):                # sub-millimetre to 1 mm inside real faces
            pts = self._face_points(120, inward, rng)
            self.assertEqual(P.signed_min_gated(self.part, pts), P.signed_min(self.part, pts))
            for p in pts[:30]:
                self.assertEqual(P.signed_min_gated(self.part, p[None]), P.signed_min(self.part, p[None]))

    def test_gate_never_turns_a_penetration_into_a_pass(self):
        rng = np.random.default_rng(4)
        pts = self._face_points(200, 3e-4, rng)
        n_neg = sum(P.signed_min(self.part, p[None]) < 0 for p in pts)
        self.assertGreater(n_neg, 0)                     # the probe does hit inside points
        for p in pts:
            self.assertEqual(P.signed_min_gated(self.part, p[None]) < 0, P.signed_min(self.part, p[None]) < 0)



@unittest.skipUnless(_root(), 'needs the design tree')
class InsideIndexTests(unittest.TestCase):
    """Amendment A3: the batched inside test and signed_min_fast return the original results."""

    @classmethod
    def setUpClass(cls):
        import json
        from trimstack.shelf_regrasp import PartSDF
        root = _root()
        scene = json.loads((Path(root) / 'scene.json').read_text())
        part = next(p for p in scene['parts'] if p['id'] == 'part3')
        cls.part = PartSDF(Path(root) / part['visual'])
        cls.idx = P.inside_index(cls.part)

    def _near_face(self, n, inward, rng):
        part = self.part
        k = rng.integers(0, len(part.v0), size=n)
        u, v = rng.uniform(size=n), rng.uniform(size=n)
        flip = u + v > 1
        u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
        pts = part.v0[k] + u[:, None] * part.e1[k] + v[:, None] * part.e2[k]
        c = part.V.mean(0)
        return pts + inward * (c - pts) / np.linalg.norm(c - pts, axis=1)[:, None]

    def test_candidates_contain_every_hitting_triangle(self):
        """Every triangle that the ray Moller test hits (over all triangles, no sel) is a candidate, per ray."""
        rng = np.random.default_rng(11)
        part = self.part
        pts = np.vstack([self._near_face(60, 1e-3, rng), part.v0[rng.integers(0, len(part.v0), 40)] + 2e-3])
        for p in pts:
            for axis, d in enumerate(part.RAYS):
                h = np.cross(d, part.e2)
                a = np.einsum('ij,ij->i', part.e1, h)
                ok = np.abs(a) > 1e-12
                f = 1. / np.where(ok, a, 1.)
                s = p - part.v0
                u = f * np.einsum('ij,ij->i', s, h)
                qv = np.cross(s, part.e1)
                v = f * (qv @ d)
                t = f * np.einsum('ij,ij->i', part.e2, qv)
                hit = np.nonzero(ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-9))[0]
                self.assertTrue(np.isin(hit, self.idx.candidates(axis, p)).all())

    def test_batched_inside_equals_original_on_near_face_points(self):
        rng = np.random.default_rng(12)
        for inward in (2e-4, 5e-4, 1e-3):
            pts = self._near_face(150, inward, rng)
            ref = np.array([self.part.inside(p) for p in pts])
            self.assertTrue(np.array_equal(self.idx.inside_many(pts), ref))

    def test_fallback_is_rare_on_near_face_points(self):
        """The batched path must be the one exercised: fallback to PartSDF.inside only for a small share of points."""
        rng = np.random.default_rng(16)
        pts = self._near_face(300, 5e-4, rng)
        calls = [0]
        orig = self.part.inside

        def counting(p):
            calls[0] += 1
            return orig(p)
        self.part.inside = counting
        try:
            self.idx.inside_many(pts)
        finally:
            del self.part.inside
        self.assertLess(calls[0], 0.05 * len(pts))

    def test_points_far_outside_are_outside(self):
        rng = np.random.default_rng(13)
        pts = rng.uniform(self.part.lo - 0.03, self.part.hi + 0.03, size=(300, 3))
        self.assertFalse(self.idx.inside_many(pts[np.any((pts < self.part.lo) | (pts > self.part.hi), axis=1)]).any())

    def test_signed_min_fast_equals_signed_min(self):
        rng = np.random.default_rng(14)
        for inward in (2e-4, 1e-3):
            cloud = self._near_face(40, inward, rng)
            self.assertEqual(P.signed_min_fast(self.part, cloud), P.signed_min(self.part, cloud))
            self.assertEqual(P.signed_min_fast(self.part, cloud, check=4), P.signed_min(self.part, cloud, check=4))
            for p in cloud[:10]:
                self.assertEqual(P.signed_min_fast(self.part, p[None]), P.signed_min(self.part, p[None]))
        self.assertEqual(P.signed_min_fast(self.part, np.array([[1., 0, 0]])), np.inf)

    def test_penetration_counterexample_keeps_its_sign(self):
        """The A2 counterexample point: the original reads a penetration of -0.927 mm. The batched test keeps it."""
        p = np.array([[-0.241715, -0.121648, -0.001040]])
        ref = P.signed_min(self.part, p)
        self.assertLess(ref, 0)
        self.assertEqual(P.signed_min_fast(self.part, p), ref)
        self.assertTrue(self.idx.inside_many(p)[0] == self.part.inside(p[0]))

    def test_mesh_penetration_counterexample_is_found_inside(self):
        """A point 0.3 mm inside a real face of the mesh is inside by both tests, with the same signed value."""
        rng = np.random.default_rng(15)
        pts = self._near_face(400, 3e-4, rng)
        ref = np.array([P.signed_min(self.part, q[None]) for q in pts])
        fast = np.array([P.signed_min_fast(self.part, q[None]) for q in pts])
        self.assertTrue(np.array_equal(ref, fast))
        self.assertGreater(np.sum(ref < 0), 0)


class ExportTests(unittest.TestCase):
    """--export (off by default): the joint knots of a passing tail, named by qpos block, and a schema check that the
    export carries no runtime truth. The only part-pose field is the labelled planner input."""

    @staticmethod
    def _knot(seed):
        return np.random.default_rng(seed).uniform(-1, 1, 50)

    def _entry(self):
        row = dict(dx=0.05, dy=0.05, yaw=15.0, z=0.6217, extrapolated=False, sol=0,
                   variant=P.family_variants()[0], hand_part_open_mm=4.95, robot_part_mm=39.86, hand_rack_mm=4.63,
                   part_rack_resting_mm=-2.98, part_rack_other_mm=2.0, com_foreaft_mm=75.7, margin_min_rad=0.012,
                   waist_path_min=[0, 0, 0], waist_path_max=[1, 1, 1])
        path = dict(approach=[self._knot(i) for i in range(9)], close=self._knot(90),
                    withdraw=[self._knot(100 + i) for i in range(8)], lift_m=0.0)
        q_st = self._knot(7)
        q_st[3:7] = [1, 0, 0, 0]
        rack = [0.415, 0.6, 0.9]
        return P.export_entry(row, path, q_st, rack), path, q_st, row

    def test_joint_blocks_are_named_qpos_slices(self):
        q = np.arange(50, dtype=float)
        k = P.joint_knot(q)
        self.assertEqual(k['legs'], list(range(7, 19)))
        self.assertEqual(k['waist'], [19., 20., 21.])
        self.assertEqual(k['right_arm'], list(range(36, 43)))
        self.assertEqual(k['right_hand'], list(range(43, 50)))

    def test_entry_shapes_and_values(self):
        e, path, q_st, row = self._entry()
        self.assertEqual(len(e['approach_pre_to_grasp']), 9)
        self.assertEqual(len(e['withdraw_after_close']), 8)
        self.assertEqual(e['cone_variant']['index'], 0)
        self.assertEqual(e['cone_variant']['L'], 0.02)
        self.assertEqual(e['approach_pre_to_grasp'][3]['right_arm'], list(map(float, path['approach'][3][36:43])))
        self.assertEqual(e['close']['right_hand'], list(map(float, path['close'][43:50])))
        self.assertAlmostEqual(e['base_xyz_rack'][0], float(q_st[0]) - 0.415)
        self.assertEqual(e['base_pose_world']['quat_wxyz'], [1.0, 0.0, 0.0, 0.0])

    def test_export_has_no_truth_fields(self):
        """Every key is an allowed planner output. The only part pose is under planner_input_not_for_runtime."""
        e, _, _, _ = self._entry()
        T = np.eye(4)
        T[:3, 3] = [0.1, 0.2, 0.3]
        e = P.finish_export(e, dict(id='part3-wc37-2415', d1_m=0.25), 'S25', 0.6217, T)
        allowed_top = {'stance', 'base_pose_world', 'base_xyz_rack', 'cone_variant', 'grasp_solution',
                       'approach_pre_to_grasp', 'close', 'withdraw_after_close', 'lift_m', 'margins',
                       'candidate', 'planner_input_not_for_runtime'}
        self.assertEqual(set(e), allowed_top)
        self.assertEqual(set(e['planner_input_not_for_runtime']), {'part_pose_bench_settle_T'})
        self.assertEqual(len(e['planner_input_not_for_runtime']['part_pose_bench_settle_T']), 4)
        bad = ('truth', 'sim', 'true', 'oracle', 'part_qpos', 'obj')

        def walk(node, path=''):
            if isinstance(node, dict):
                for key, val in node.items():
                    self.assertFalse(any(b in key.lower() for b in bad), path + '/' + key)
                    walk(val, path + '/' + key)
            elif isinstance(node, list):
                for i, val in enumerate(node):
                    walk(val, '%s[%d]' % (path, i))
        walk(e)

    def test_none_margin_is_strict_json(self):
        e, path, q_st, row = self._entry()
        row['hand_part_open_mm'] = None
        e = P.export_entry(row, path, q_st, [0.415, 0.6, 0.9])
        import json
        json.dumps(e, allow_nan=False)
        self.assertIsNone(e['margins']['hand_part_open_mm'])

    def test_default_is_off(self):
        self.assertIs(P.Checker.keep_paths, False)

    def test_export_writes_strict_json_from_entry(self):
        import json
        import tempfile
        e, _, _, _ = self._entry()
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'x.json'
            p.write_text(json.dumps(dict(entries=[e]), allow_nan=False))
            back = json.loads(p.read_text())
        self.assertEqual(len(back['entries'][0]['withdraw_after_close']), 8)


if __name__ == '__main__':
    unittest.main()
