"""Physics-free checks for the destination insertion planner. Run: python -m unittest trimstack.test_insert_plan

No simulation is stepped. The design-data checks need TRIM_ROOT and are skipped without it."""
import json
import os
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack.insert_plan import (InsertPlanner, ROT_X_90, SETBACK_M, FRONT_OFF_M, PUSH_STANDOFF_M, _quat_wxyz,
                                   _undo_turn, _rot_y_world, mj_quat_to_mat, end_face, end_patch, pre_contact_target)

ROOT = os.environ.get('TRIM_ROOT')


def _rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1., 0, 0], [0, c, -s], [0, s, c]])


class RotationConventions(unittest.TestCase):
    def test_target_is_placement_quaternion(self):
        # Amendment 10 / scene placement quaternion wxyz (0.7071, 0.7071, 0, 0): +90 degrees about x.
        self.assertTrue(np.allclose(np.abs(_quat_wxyz(ROT_X_90)), [0.70710678, 0.70710678, 0, 0], atol=1e-6))
        self.assertTrue(np.allclose(ROT_X_90[:, 0], [1, 0, 0]))  # long axis stays on +x
        self.assertTrue(np.allclose(ROT_X_90[:, 1], [0, 0, 1]))  # CAD y (0.170 m) points up

    def test_quaternion_round_trip(self):
        rng = np.random.default_rng(3)
        for _ in range(20):
            R = Rotation.random(random_state=rng.integers(1 << 31)).as_matrix()
            self.assertTrue(np.allclose(mj_quat_to_mat(_quat_wxyz(R)), R, atol=1e-9))

    def test_undo_turn_recovers_pitch(self):
        # A pre-turn pose with the long axis horizontal along +x, then a pitch about world y.
        R_pre = _rot_x(1.9)
        for theta in (0.3, 0.9, 1.4):
            R_hold = _rot_y_world(theta) @ R_pre
            R_back, th = _undo_turn(R_hold)
            self.assertAlmostEqual(th, theta, delta=2e-3)
            self.assertTrue(np.allclose(R_back[:, 0], [1, 0, 0], atol=2e-3))


class TargetGeometry(unittest.TestCase):
    """Target origins from CAD extents alone (no model compile)."""

    def _planner(self, lo, hi, mouth_x=0., y_c=-0.2475, z_c=1.17):
        P = InsertPlanner.__new__(InsertPlanner)
        P.mouth_x, P.y_c, P.z_c = mouth_x, y_c, z_c
        P.lo, P.hi = np.asarray(lo, float), np.asarray(hi, float)
        return P

    def setUp(self):
        self.lo = [-0.2258, -0.0852, -0.0406]
        self.hi = [0.2258, 0.0852, 0.0406]

    def test_align_front_end_outside_mouth(self):
        o_align, _ = self._planner(self.lo, self.hi).targets()
        self.assertAlmostEqual(o_align[0] + self.hi[0], -FRONT_OFF_M, places=9)
        self.assertEqual(o_align[1:].tolist(), [-0.2475, 1.17])

    def test_gripped_end_sits_setback_inside_mouth(self):
        _, o_final = self._planner(self.lo, self.hi).targets()
        self.assertAlmostEqual(o_final[0] + self.lo[0], SETBACK_M, places=9)

    def test_insert_travel_is_pick_scale(self):
        o_align, o_final = self._planner(self.lo, self.hi).targets()
        self.assertAlmostEqual(o_final[0] - o_align[0], 0.4876, places=3)

    @unittest.skipUnless(ROOT and (Path(ROOT) / 'scene.json').exists(), 'needs TRIM_ROOT')
    def test_final_origin_matches_source_placement(self):
        scene = json.loads((Path(ROOT) / 'scene.json').read_text())
        s13 = [p for p in scene['placements'] if p['part'] == 'part1' and p['slot'] == 'S13'][0]
        part = [p for p in scene['parts'] if p['id'] == 'part1'][0]
        size = np.asarray(part['size_m'], float)
        # Source placement: the gripped end sits SETBACK_M inside the source mouth (x = 0).
        self.assertAlmostEqual(s13['pos'][0], SETBACK_M + size[0] / 2, delta=2e-4)
        _, o_final = self._planner([-size[0] / 2, -size[1] / 2, -size[2] / 2],
                                   [size[0] / 2, size[1] / 2, size[2] / 2]).targets()
        self.assertAlmostEqual(o_final[0], s13['pos'][0], delta=2e-4)


class PushGeometry(unittest.TestCase):
    """Post-release push geometry from a synthetic box and pose (no model compile, no simulation)."""

    def setUp(self):
        lo, hi = np.array([-0.2258, -0.0852, -0.0406]), np.array([0.2258, 0.0852, 0.0406])
        self.verts = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        self.lo = lo

    def test_end_cap_centre_and_normal_under_roll_and_yaw(self):
        # a leaning part: roll about the long axis (x), then a small yaw about z; the cap stays on the -x end
        R = Rotation.from_euler('xyz', [0.26, 0., 0.05]).as_matrix()
        p = np.array([0.11, -0.2475, 1.03])
        face = end_face(self.verts, p, R)
        self.assertTrue(np.allclose(face['centre'], p + R @ np.array([self.lo[0], 0., 0.]), atol=1e-9))
        self.assertTrue(np.allclose(face['normal'], -R @ np.array([1., 0., 0.]), atol=1e-6))
        self.assertAlmostEqual(face['x_min'], float((self.verts @ R.T + p)[:, 0].min()), delta=1e-12)
        self.assertEqual(face['n_vertices'], 4)

    def test_push_patch_is_the_broad_minus_x_surface_at_com_height(self):
        # two -x facing squares (at com height and far below it) and one +x facing square: only the first is chosen
        def sq(x, y, z, s, normal_x):
            a, b, c, d = [x, y - s, z - s], [x, y + s, z - s], [x, y + s, z + s], [x, y - s, z + s]
            return [[a, c, b], [a, d, c]] if normal_x < 0 else [[a, b, c], [a, c, d]]
        tris = np.array(sq(-0.2, 0.0, 0.0, 0.01, -1.) + sq(-0.2, -0.07, 0.0, 0.01, -1.)
                        + sq(-0.19, 0.0, 0.0, 0.01, +1.) + sq(-0.1, 0.0, 0.0, 0.01, -1.))
        centre, area = end_patch(tris, com_y=0.0, depth=0.02, band=0.015)
        self.assertAlmostEqual(centre[0], -0.2, places=9)   # the +x face and the far one are excluded
        self.assertAlmostEqual(centre[1], 0.0, places=9)
        self.assertAlmostEqual(area, 0.02 * 0.02, places=12)   # only the square at COM height is in the band
        self.assertIsNone(end_patch(tris, com_y=0.5, depth=0.02, band=0.015))

    def test_pre_contact_target_is_standoff_behind_the_centre(self):
        face_c = np.array([0.1, -0.2475, 1.12])
        t = pre_contact_target(face_c)
        self.assertAlmostEqual(t[0], face_c[0] - PUSH_STANDOFF_M, places=12)
        self.assertEqual(t[1:].tolist(), face_c[1:].tolist())


class PieceGeometry(unittest.TestCase):
    """Sanity only: the planning copy holds the bench's convex pieces (146, same frame), and the piece query returns
    finite distances. It does NOT yet compare against the hull distance at the out27 measured pose (not stored), so the
    false hull overlap (-83.8 mm) is not verified as removed by a test."""

    @unittest.skipUnless(ROOT and (Path(ROOT) / 'scene.json').exists(), 'needs TRIM_ROOT')
    def test_piece_query_matches_brute_force_minimum(self):
        """The bounding-box prefilter must not change the answer: _pieces_dist equals the brute-force minimum of
        mj_geomDistance over every piece x rack geom pair, at poses with and without penetration. The piece union
        also spans the CAD box (the hull is the same frame)."""
        import mujoco as mj
        from trimstack.insert_bench import DOCK_BASE
        from trimstack.insert_plan import _part_pieces
        P = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                          torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.17)
        self.assertEqual(len(P.piece_geoms), len(_part_pieces(ROOT)))
        V = np.asarray(P.hull_V)
        self.assertAlmostEqual(float(np.abs(V).max(axis=0)[0]), 0.2258, places=3)
        q = np.zeros(50)
        q[:7] = DOCK_BASE
        d = P.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(P.m, d)
        z = np.zeros(6)
        for pose in [(np.array([0.12, P.y_c, 1.17]), ROT_X_90), (np.array([0.05, P.y_c, 1.10]), ROT_X_90)]:
            got = P._pieces_dist(d, P.rack_geoms, 0.05, pose)[0]
            P._place_pieces(d, pose)
            brute = min(mj.mj_geomDistance(P.m, d, g, r, 0.05, z)
                        for g in P.piece_geoms for r in P.rack_geoms)
            self.assertAlmostEqual(got, min(brute, 0.05), places=6)


class Guards(unittest.TestCase):
    def test_plus_x_grip_is_refused_before_any_model_work(self):
        P = InsertPlanner.__new__(InsertPlanner)
        cand = {'id': 'plus-x', 'T_part_hand': np.array([[1, 0, 0, .1], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]]).tolist(),
                'open': {}, 'close': {}}
        with self.assertRaises(ValueError):
            P.plan(np.zeros(50), np.eye(4), cand)

    @unittest.skipUnless(ROOT and (Path(ROOT) / 'scene.json').exists(), 'needs TRIM_ROOT')
    def test_source_slot_is_refused(self):
        with self.assertRaises(ValueError):
            InsertPlanner(ROOT, 'S13', [-0.5, 0.07, 0.784, 1, 0, 0, 0])


PART1_PIECES_SHA256 = 'e2767c3d71c6f807c065a39ab89cee47870c2d0735dfbb9cb71da4b84df7f18b'


@unittest.skipUnless(ROOT and (Path(ROOT) / 'scene.json').exists(), 'needs TRIM_ROOT')
class PartFamilies(unittest.TestCase):
    """Part family is an argument; part1 output is unchanged (hash of its 146 bench pieces recorded before the
    generalisation); compatibility follows the slot table."""

    def test_part1_pieces_unchanged(self):
        # The manifest route (.obj read in float64, since 0e9a82dc9) differs from the old bench route (float32 mesh vertices
        # in the bench model, hash e2767c3d...) by up to 6.6e-9 m (about 7 nm). A bit-exact hash cannot hold, so the test checks:
        # piece count, vertex count and vertex order exact; vertices within 1e-7 m of the bench route, computed here.
        from trimstack.insert_plan import _part_pieces, mj_quat_to_mat
        from trimstack.engine import scene_for, model
        P = _part_pieces(ROOT)
        ms = model(scene_for('S15', 'standard', True, ROOT))
        old = []
        for g in range(ms.ngeom):
            if ms.body(ms.geom_bodyid[g]).name == 'part_S15' and (ms.geom(g).name or '').startswith('part_S15_h'):
                mid = ms.geom_dataid[g]; adr, n = ms.mesh_vertadr[mid], ms.mesh_vertnum[mid]
                old.append(ms.mesh_vert[adr:adr + n].astype(float) @ mj_quat_to_mat(ms.geom_quat[g]).T + ms.geom_pos[g])
        self.assertEqual(len(P), len(old))
        self.assertEqual([len(V) for V in P], [len(V) for V in old])
        worst = max(float(np.max(np.abs(a - b))) for a, b in zip(P, old))
        self.assertLess(worst, 1e-7)
        # the bench route itself still gives the reference hash (the pin is kept)
        import hashlib
        h = hashlib.sha256()
        for V in old:
            h.update(np.ascontiguousarray(V, dtype=np.float64).tobytes())
        self.assertEqual(h.hexdigest(), PART1_PIECES_SHA256)

    def test_compatibility_table(self):
        from trimstack.insert_bench import DOCK_BASE
        InsertPlanner(ROOT, 'D13', DOCK_BASE, z_c=0.693, part_id='part3')
        InsertPlanner(ROOT, 'D01', DOCK_BASE, z_c=1.17, part_id='part2')
        with self.assertRaises(ValueError):
            InsertPlanner(ROOT, 'D13', DOCK_BASE, z_c=0.693)              # part1 not listed at D13
        with self.assertRaises(ValueError):
            InsertPlanner(ROOT, 'D01', DOCK_BASE, z_c=1.17, part_id='part3')

    def test_piece_extents_match_cad(self):
        from trimstack.insert_plan import _part_pieces
        for pid, size in (('part2', (0.807, 0.098, 0.075)), ('part3', (0.494, 0.244, 0.071))):
            V = np.concatenate(_part_pieces(ROOT, pid))
            ext = V.max(0) - V.min(0)
            np.testing.assert_allclose(np.sort(ext), np.sort(size), atol=0.003)


class SimRestPartRack(unittest.TestCase):
    """The planner's part-rack distance at the physics rest poses (world frame, release_map_rest_poses.json) is contact
    (within a few tenths of a mm), not a gap or a penetration. Regression for a planner/sim mismatch that was really a
    z-search bug in the tail slide tool (the planner rack agrees with the sim rests)."""

    @unittest.skipUnless(ROOT, 'needs TRIM_ROOT')
    def test_part_rack_is_contact_at_rest_poses(self):
        import mujoco as mj
        from trimstack.insert_bench import DOCK_BASE
        from trimstack.insert_plan import PART_QUERY_M
        rest_json = Path(__file__).resolve().parents[1] / 'validation' / 'insert_tail_study' / 'release_map_rest_poses.json'
        rm = json.loads(rest_json.read_text())
        P = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                          torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.17)
        mj.mj_kinematics(P.m, P.arm.d)
        for case in rm['cases']:
            run = next(r for r in case['runs'] if r.get('seed') is None)
            pose = np.asarray(run['final_pose_m_wxyz'], float)
            R = np.empty(9)
            mj.mju_quat2Mat(R, pose[3:7])
            dist = P._pieces_dist(P.arm.d, P.rack_geoms, PART_QUERY_M, (pose[:3], R.reshape(3, 3)))[0]
            # signed distance (negative = penetration): a rest in contact is about 0 (within the 0.05 mm contact tolerance)
            self.assertLess(dist * 1e3, 0.5, 'trailing %s mm: part not in contact with the rack' % case['trailing_end_x_mm'])
            self.assertGreater(dist * 1e3, -0.5, 'trailing %s mm: part penetrates the rack' % case['trailing_end_x_mm'])


if __name__ == '__main__':
    unittest.main()
