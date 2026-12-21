"""Unit tests: insert_bench sweep plumbing (range/lateral/yaw base offsets, actual in-hand pose perturbation).
Plumbing only; the planner and the simulator are not run here. Development."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import insert_bench as ib


def _wxyz_to_rot(q):
    return Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()


class BaseOffsetTest(unittest.TestCase):
    def test_zero_offsets_reproduce_the_dock_base(self):
        b = ib.base_pose_offset(0., 0.)
        self.assertTrue(np.allclose(b, ib.DOCK_BASE, atol=1e-12))

    def test_range_offset_moves_the_pelvis_back_in_x(self):
        b = ib.base_pose_offset(0., 0., dr_m=0.02)
        self.assertAlmostEqual(b[0], ib.DOCK_BASE[0] - 0.02, places=12)
        self.assertAlmostEqual(b[1], ib.DOCK_BASE[1], places=12)

    def test_lateral_offset_moves_y(self):
        b = ib.base_pose_offset(0.02, 0.)
        self.assertAlmostEqual(b[1], ib.DOCK_BASE[1] + 0.02, places=12)
        self.assertAlmostEqual(b[0], ib.DOCK_BASE[0], places=12)

    def test_yaw_offset_is_about_z_by_the_given_angle(self):
        b = ib.base_pose_offset(0., 2.0)
        yaw = np.degrees(np.arctan2(_wxyz_to_rot(b[3:7])[1, 0], _wxyz_to_rot(b[3:7])[0, 0]))
        base_yaw = np.degrees(np.arctan2(_wxyz_to_rot(ib.DOCK_BASE[3:7])[1, 0], _wxyz_to_rot(ib.DOCK_BASE[3:7])[0, 0]))
        self.assertAlmostEqual(yaw - base_yaw, 2.0, places=9)

    def test_offsets_combine_independently(self):
        b = ib.base_pose_offset(0.01, 0., dr_m=0.015)
        self.assertAlmostEqual(b[0], ib.DOCK_BASE[0] - 0.015, places=12)
        self.assertAlmostEqual(b[1], ib.DOCK_BASE[1] + 0.01, places=12)


class InHandPerturbTest(unittest.TestCase):
    def setUp(self):
        self.Tw = np.eye(4)
        self.Tw[:3, 3] = [0.3, -0.1, 0.9]
        self.T = np.eye(4)
        self.T[:3, 3] = [0.01, 0.02, 0.03]

    def test_none_is_identity(self):
        self.assertIs(ib.perturb_part(self.Tw, self.T, None, None), self.T)

    def test_translation_is_applied_in_the_world_frame(self):
        T2 = ib.perturb_part(self.Tw, self.T, [3., 0., -4.], None)
        Pw = self.Tw @ self.T
        Pw2 = self.Tw @ T2
        self.assertTrue(np.allclose(Pw2[:3, 3] - Pw[:3, 3], np.array([3., 0., -4.]) * 1e-3, atol=1e-12))

    def test_rotation_keeps_the_part_origin_and_has_the_given_angle(self):
        T2 = ib.perturb_part(self.Tw, self.T, None, [0., 0., 0.9])
        Pw = self.Tw @ self.T
        Pw2 = self.Tw @ T2
        self.assertTrue(np.allclose(Pw2[:3, 3], Pw[:3, 3], atol=1e-12))
        ang = np.degrees(np.linalg.norm(Rotation.from_matrix(Pw2[:3, :3] @ Pw[:3, :3].T).as_rotvec()))
        self.assertAlmostEqual(ang, 0.9, places=9)

    def test_translation_and_rotation_both_apply(self):
        T2 = ib.perturb_part(self.Tw, self.T, [3., 0., 0.], [0., 0., 0.9])
        self.assertFalse(np.allclose(T2, self.T))


if __name__ == '__main__':
    unittest.main()
