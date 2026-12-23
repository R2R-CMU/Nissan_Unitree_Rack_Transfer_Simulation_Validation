"""Route module: format checks, wrist-target inverse, and re-solving the same rack target at shifted base estimates.
The base test needs the scene model (TRIM_TEST_SCENE, TRIM_ROOT); it is skipped when they are not set."""
import json
import os
import unittest

import numpy as np

from trimstack import route as RT

SCENE = os.environ.get('TRIM_TEST_SCENE')
ROOT = os.environ.get('TRIM_ROOT')
NEED_MODEL = unittest.skipUnless(SCENE and ROOT, 'set TRIM_TEST_SCENE and TRIM_ROOT')


def _wp(name='entry', **kw):
    d = dict(name=name, phase='placement', seconds=2.0, part_xyz=[0.1, 0.2, 1.0], part_R=np.eye(3).tolist())
    d.update(kw)
    return d


def _route(**kw):
    d = dict(format=RT.FORMAT, frame='rack', slot='D01', part_id='part1', waypoints=[_wp()])
    d.update(kw)
    return d


class Format(unittest.TestCase):
    def test_valid_route_loads(self):
        self.assertEqual(len(RT.load(json.dumps(_route()))['waypoints']), 1)

    def test_wrong_frame_refused(self):
        with self.assertRaises(RT.RouteError):
            RT.load(_route(frame='robot'))

    def test_bad_seconds_and_rotation_refused(self):
        with self.assertRaises(RT.RouteError):
            RT.load(_route(waypoints=[_wp(seconds=0.0)]))
        with self.assertRaises(RT.RouteError):
            RT.load(_route(waypoints=[_wp(part_R=(2 * np.eye(3)).tolist())]))

    def test_nonfinite_refused(self):
        with self.assertRaises(RT.RouteError):
            RT.load(_route(waypoints=[_wp(part_xyz=[float('nan'), 0, 1])]))

    def test_empty_refused(self):
        with self.assertRaises(RT.RouteError):
            RT.load(_route(waypoints=[]))


class WristTarget(unittest.TestCase):
    def test_inverse_of_in_hand_transform(self):
        T = np.eye(4)
        T[:3, :3] = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]]); T[:3, 3] = [0.02, -0.01, 0.07]
        part_R = np.array([[0.6, -0.8, 0], [0.8, 0.6, 0], [0, 0, 1.0]])
        part_xyz = np.array([-0.4, 0.1, 1.0])
        pw, Rw = RT.wrist_target(part_xyz, part_R, T)
        self.assertTrue(np.allclose(pw + Rw @ T[:3, 3], part_xyz, atol=1e-12))
        self.assertTrue(np.allclose(Rw @ T[:3, :3], part_R, atol=1e-12))


@NEED_MODEL
class BaseErrors(unittest.TestCase):
    """A rack-frame wrist target taken from a reachable posture is solved again at base estimates off by 10/20 mm and 2 deg."""

    def test_resolve_at_shifted_base(self):
        import mujoco as mj
        from pathlib import Path
        from trimstack import transfer_place as tplace
        from trimstack.insert_plan import InsertPlanner
        root = Path(ROOT)
        base0 = tplace.base_estimate(0.40, 0.03, 0.0)
        pl = InsertPlanner(root, 'D01', base0, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]),
                           z_c=tplace.PLACE_ZC_PART1_D01, part_id='part1', left_roll=None)
        q = np.zeros(50); q[:7] = base0
        q[36:43] = np.array([-0.5, -0.5, -0.3, -0.5, 0.8, 1.0, -0.4])
        d = pl.arm.d
        d.qpos[:] = q; mj.mj_kinematics(pl.arm.m, d)
        wp = np.array(d.xpos[pl.arm.hand]).copy(); wR = np.array(d.xmat[pl.arm.hand]).reshape(3, 3).copy()
        for dx, dy, dyaw in [(0.010, 0.0, 0.0), (-0.020, 0.0, 0.0), (0.0, 0.010, 0.0), (0.0, 0.0, np.radians(2.0)), (0.0, 0.0, -np.radians(2.0))]:
            base1 = tplace.base_estimate(0.40 + dx, 0.03 + dy, dyaw)
            pl1 = InsertPlanner(root, 'D01', base1, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]),
                                z_c=tplace.PLACE_ZC_PART1_D01, part_id='part1', left_roll=None)
            pl1.arm.ik_restart = True
            seed = q.copy(); seed[:7] = base1
            try:
                pl1.arm.solve(seed, wp, wR)
                ok = True
            except Exception:
                ok = False
            self.assertTrue(ok, 'base error (%g, %g, %g) not re-solved' % (dx, dy, dyaw))


if __name__ == '__main__':
    unittest.main()
