"""Physics-free checks for the destination insertion planner. Run: python -m unittest trimstack.test_insert_plan

No simulation is stepped. The design-data checks need TRIM_ROOT and are skipped without it."""
import json
import os
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import insert_plan as ip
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


# part1 collision pieces (design-tree manifest). Order-invariant and tolerant to float rounding: the bench-model route
# (commit 0e9a82dc) and the manifest route give the same geometry within 7 nm, with vertices in a different order,
# so a byte hash is not a geometry check (development; gate pending; NOTES 39aa).
PART1_PIECE_COUNT = 146
PART1_VERT_COUNTS_SHA256 = '403e47f7dc570d6e9b3bdf02c11ccfbd839793101325bfe1d4f634427291563d'   # int64 per-piece vertex counts
PART1_CENTROID_SUM = (10.539308400, -1.388475636, 0.843489931)          # sum of per-piece vertex means (m)
PART1_CENTROID_MOMENT = (969.197644593, -175.356810093, 52.305514099)   # sum_i i * mean_i (catches piece reordering)
PART1_BBOX = ((-0.225790352, -0.085191838, -0.040575094), (0.225790352, 0.085191838, 0.040575095))


@unittest.skipUnless(ROOT and (Path(ROOT) / 'scene.json').exists(), 'needs TRIM_ROOT')
class PartFamilies(unittest.TestCase):
    """Part family is an argument; part1 pieces are pinned by order-invariant statistics (NOTES 39aa); compatibility
    follows the slot table."""

    def test_part1_pieces_unchanged(self):
        import hashlib
        from trimstack.insert_plan import _part_pieces
        P = _part_pieces(ROOT)
        self.assertEqual(len(P), PART1_PIECE_COUNT)
        n = np.array([len(V) for V in P], dtype=np.int64)
        self.assertEqual(hashlib.sha256(n.tobytes()).hexdigest(), PART1_VERT_COUNTS_SHA256)
        C = np.array([V.mean(0) for V in P])
        np.testing.assert_allclose(C.sum(0), PART1_CENTROID_SUM, atol=1e-6)
        np.testing.assert_allclose((np.arange(len(P))[:, None] * C).sum(0), PART1_CENTROID_MOMENT, atol=1e-4)
        A = np.concatenate(P)
        np.testing.assert_allclose([A.min(0), A.max(0)], PART1_BBOX, atol=1e-6)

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


if __name__ == '__main__':
    unittest.main()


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


class SetDownPreload(unittest.TestCase):
    """NOTES 39ad: with TRIM_SETDOWN_PRELOAD the set-down end sits at the shelf contact plus a small press, and the
    hand-derived part origin agrees with the planned contact height within SETDOWN_AGREE_M (stated before the run)."""

    def test_defaults_and_stated_tolerances(self):
        self.assertLessEqual(ip.SETDOWN_PRELOAD_M, ip.SETDOWN_AGREE_M)
        self.assertGreater(ip.SETDOWN_OVER_M, ip.SETDOWN_AGREE_M)     # the default overtravel is outside the tolerance

    @unittest.skipUnless(ROOT and os.environ.get('TRIM_HOLD_RUN') and os.environ.get('TRIM_CANDIDATE_LIB'),
                         'needs TRIM_ROOT, TRIM_HOLD_RUN and TRIM_CANDIDATE_LIB')
    def test_setdown_end_agrees_with_contact(self):
        from trimstack import insert_bench as ib, transfer_place as tp, band_check as bc
        cand = bc._library_candidate('part1-83-66784-c80')
        m = ib.model(ib.scene_for('S15', 'standard', True, ib.ROOT))
        q_hold, T_truth, _ = ib.hold_frames(m, ib.HOLD_RUN)
        prev = (ip.SUPPORTED_RELEASE, ip.SETDOWN_PRELOAD_ON)
        ip.SUPPORTED_RELEASE, ip.SETDOWN_PRELOAD_ON = True, True
        try:
            pl = ip.InsertPlanner(ib.ROOT, 'D01', bc._base(0.06, 0., 0.), torso_align=np.array([-0.2, 0., 0.]),
                                  torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01)
            pl.arm.ik_restart = tp.IK_RESTART
            _segs, info = pl.plan_setdown(q_hold, np.asarray(T_truth, float), cand, **dict(tp.PLACE_SETTINGS))
            qend = info['stages'][-1][2][-1]
            z_end = pl._part_pose(qend)[2, 3]
            self.assertLessEqual(abs(z_end - pl._last_z_c), ip.SETDOWN_AGREE_M + 1e-9)     # the stated rule
            self.assertLess(abs(z_end - (pl._last_z_c - ip.SETDOWN_PRELOAD_M)), 5e-5)       # IK tracks the planned end
            self.assertAlmostEqual(pl.report['set_down_over_mm'], 1e3 * ip.SETDOWN_PRELOAD_M)  # flag branch taken
        finally:
            ip.SUPPORTED_RELEASE, ip.SETDOWN_PRELOAD_ON = prev


class ReleaseStartDepth(unittest.TestCase):
    """NOTES 39ad amendment 1: with TRIM_RELEASE_START_DEPTH the release reference is each body's measured starting depth
    minus 0.1 mm. Functional checks at the 9312 hold (skipped without the hold run and candidate library)."""

    @unittest.skipUnless(ROOT and os.environ.get('TRIM_HOLD_RUN') and os.environ.get('TRIM_CANDIDATE_LIB'),
                         'needs TRIM_ROOT, TRIM_HOLD_RUN and TRIM_CANDIDATE_LIB')
    def test_opening_passes_from_measured_contact_and_thresholds_are_stated(self):
        from trimstack import insert_bench as ib, transfer_place as tp, band_check as bc
        cand = bc._library_candidate('part1-83-66784-c80')
        m = ib.model(ib.scene_for('S15', 'standard', True, ib.ROOT))
        q_hold, T_truth, _ = ib.hold_frames(m, ib.HOLD_RUN)
        q_hold = np.asarray(q_hold, float).copy()
        prev = (ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH, ip.SETDOWN_PRELOAD_ON)
        ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH, ip.SETDOWN_PRELOAD_ON = True, True, True, True
        try:
            pl = ip.InsertPlanner(ib.ROOT, 'D01', bc._base(0.06, 0., 0.), torso_align=np.array([-0.2, 0., 0.]),
                                  torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01)
            pl.arm.ik_restart = tp.IK_RESTART
            settings = dict(tp.PLACE_SETTINGS, squeeze=0.0)
            try:
                pl.plan(q_hold, np.asarray(T_truth, float), cand, hold_fingers=q_hold[43:50], closed_from_hold=True, **settings)
            except (ip.Unreachable, ValueError):
                pass                                    # the retract may refuse; the opening is what is tested here
            ro = pl.report.get('release_open', {})
            self.assertEqual(set(ro), {'thumb', 'middle', 'index'})
            for g, rec in ro.items():
                self.assertIsNotNone(rec['f_pass'], g)  # every group opens from its measured contact
            rep_s = pl.report['release_start_depth_mm']         # start depths in mm, keyed by short body name
            thr = pl._release_thr                                # thresholds in m, keyed by body name
            self.assertEqual(len(thr), len(rep_s))
            for name, v_mm in rep_s.items():
                key = [b for b in thr if b.replace('right_hand_', '') == name]
                self.assertEqual(len(key), 1, name)
                # each threshold is min(start depth, 0) minus the 0.1 mm tolerance
                self.assertAlmostEqual(thr[key[0]], min(1e-3 * v_mm, 0.) - 1e-4, places=6)
        finally:
            ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH, ip.SETDOWN_PRELOAD_ON = prev


class ReleaseStartDepthRefusals(unittest.TestCase):
    """NOTES 39ad amendment 1: refusals under the start-depth rule (the walk and the retract sweep)."""

    @unittest.skipUnless(ROOT and os.environ.get('TRIM_HOLD_RUN') and os.environ.get('TRIM_CANDIDATE_LIB'),
                         'needs TRIM_ROOT, TRIM_HOLD_RUN and TRIM_CANDIDATE_LIB')
    def test_walk_and_retract_refuse_deeper_than_start(self):
        from trimstack import insert_bench as ib, transfer_place as tp, band_check as bc
        from trimstack import insert_plan as ipm
        cand = bc._library_candidate('part1-83-66784-c80')
        m = ib.model(ib.scene_for('S15', 'standard', True, ib.ROOT))
        q_hold, T_truth, _ = ib.hold_frames(m, ib.HOLD_RUN)
        q_hold = np.asarray(q_hold, float).copy()
        prev = (ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH, ip.SETDOWN_PRELOAD_ON, ip.START_DEPTH_TOL_M)
        ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH, ip.SETDOWN_PRELOAD_ON = True, True, True, True
        try:
            pl = ip.InsertPlanner(ib.ROOT, 'D01', bc._base(0.06, 0., 0.), torso_align=np.array([-0.2, 0., 0.]),
                                  torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01)
            pl.arm.ik_restart = tp.IK_RESTART
            # (a) walk: a threshold stricter than the measured contact (min(s,0)+0.5 mm) must refuse at the first grid point
            ip.START_DEPTH_TOL_M = -5e-4
            pl._release_thr = None
            with self.assertRaises(ipm.Unreachable) as cm:
                st = pl._plan_prefix(q_hold=q_hold, T_wrist_part=np.asarray(T_truth, float), candidate=cand,
                                     **dict(tp.PLACE_SETTINGS, squeeze=0.0, hold_fingers=q_hold[43:50], closed_from_hold=True))
            self.assertTrue(str(cm.exception).startswith('release:'), str(cm.exception))
            ip.START_DEPTH_TOL_M = prev[4]
            # (b) retract sweep: a sample with one body 0.05 mm below its threshold is refused
            pl = ip.InsertPlanner(ib.ROOT, 'D01', bc._base(0.06, 0., 0.), torso_align=np.array([-0.2, 0., 0.]),
                                  torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01)
            pl.arm.ik_restart = tp.IK_RESTART
            pl.set_in_hand(np.asarray(T_truth, float))
            pl._lever_part = pl._part_lever(q_hold)
            pose_rel = (np.asarray(pl._part_pose(q_hold)[:3, 3], float), pl._part_pose(q_hold)[:3, :3])
            d = pl._body_dists(q_hold, 'part', pose=pose_rel)
            pl._release_thr = {b: v + 5e-5 for b, v in d.items()}     # every body is 0.05 mm below its threshold
            ok, _info = pl._swept_ok([q_hold, q_hold], pose_rel)
            self.assertFalse(ok)
            pl._release_thr = None
            with self.assertRaises(ValueError):
                pl._swept_ok([q_hold], pose_rel)
        finally:
            ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH, ip.SETDOWN_PRELOAD_ON, ip.START_DEPTH_TOL_M = prev


class ReversedRetract(unittest.TestCase):
    """NOTES 39ad amendment 2: supported-release retract as the placement path reversed (TRIM_RETRACT_REVERSED)."""

    def _inputs(self):
        from trimstack import insert_bench as ib, transfer_place as tp, band_check as bc
        cand = bc._library_candidate('part1-83-66784-c80')
        m = ib.model(ib.scene_for('S15', 'standard', True, ib.ROOT))
        q_hold, T_truth, _ = ib.hold_frames(m, ib.HOLD_RUN)
        pl = ip.InsertPlanner(ib.ROOT, 'D01', bc._base(0.06, 0., 0.), torso_align=np.array([-0.2, 0., 0.]),
                              torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01)
        pl.arm.ik_restart = tp.IK_RESTART
        return cand, np.asarray(q_hold, float).copy(), np.asarray(T_truth, float), pl, tp

    @unittest.skipUnless(ROOT and os.environ.get('TRIM_HOLD_RUN') and os.environ.get('TRIM_CANDIDATE_LIB'),
                         'needs TRIM_ROOT, TRIM_HOLD_RUN and TRIM_CANDIDATE_LIB')
    def test_full_plan_accepts_with_minimal_opening(self):
        prev = (ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH, ip.SETDOWN_PRELOAD_ON, ip.RETRACT_REVERSED)
        ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH = True, True, True
        ip.SETDOWN_PRELOAD_ON, ip.RETRACT_REVERSED = True, True
        try:
            cand, q_hold, T_truth, pl, tp = self._inputs()
            segs = pl.plan(q_hold, T_truth, cand, hold_fingers=q_hold[43:50], closed_from_hold=True,
                           **dict(tp.PLACE_SETTINGS, squeeze=0.0))
            self.assertIsNone(pl.report.get('failure'))
            names = [s[0] for s in segs]
            self.assertIn('retract', names)
            self.assertIn('walk posture', names)
            self.assertNotIn('open out', names)                       # the reversed retract keeps its own opening
            by = {nm: qs for nm, _sec, qs, _p in segs}
            fin_rel_end = np.asarray(by['release'][-1][-7:], float)
            fin_ret = np.asarray(by['retract'][0][-7:], float)
            np.testing.assert_allclose(fin_rel_end, fin_ret, atol=1e-9)   # no step at the release-to-retract boundary
            for q in by['retract']:
                np.testing.assert_allclose(q[-7:], fin_ret, atol=1e-12)  # constant finger opening through the retract
            rr = pl.report['retract_reversed']
            self.assertGreaterEqual(rr['u'], 0.0)
            self.assertLessEqual(rr['u'], 1.0)
            self.assertGreaterEqual(rr['end_slack_mm'], 0.0)
        finally:
            ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH, ip.SETDOWN_PRELOAD_ON, ip.RETRACT_REVERSED = prev

    @unittest.skipUnless(ROOT and os.environ.get('TRIM_HOLD_RUN') and os.environ.get('TRIM_CANDIDATE_LIB'),
                         'needs TRIM_ROOT, TRIM_HOLD_RUN and TRIM_CANDIDATE_LIB')
    def test_refuses_and_names_body_u_and_fraction(self):
        prev = (ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH, ip.SETDOWN_PRELOAD_ON, ip.RETRACT_REVERSED)
        ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH = True, True, True
        ip.SETDOWN_PRELOAD_ON, ip.RETRACT_REVERSED = True, True
        try:
            cand, q_hold, T_truth, pl, tp = self._inputs()
            st = pl._plan_prefix(q_hold=q_hold, T_wrist_part=T_truth, candidate=cand, hold_fingers=q_hold[43:50],
                                 closed_from_hold=True, **dict(tp.PLACE_SETTINGS, squeeze=0.0))
            # every body's threshold is 1 m, so every opening fails on the first sample
            pl._release_thr = {b: 1.0 for b in pl._release_thr}
            with self.assertRaises(ip.Unreachable) as cm:
                pl._reversed_retract(st['stages'], st['qi'], st['fing_now'], st['opened_rel'], (st['o_rest'], st['R_ins']))
            msg = str(cm.exception)
            self.assertTrue(msg.startswith('retract reversed'), msg)
            self.assertIn('best u', msg)
            self.assertIn('path fraction', msg)
            self.assertIn('right_hand_', msg)
        finally:
            ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH, ip.SETDOWN_PRELOAD_ON, ip.RETRACT_REVERSED = prev
