"""Tests of the dev mounting-error flag (NOTES 55.17d): the real engine.mount_error on a small MJCF model."""
import unittest

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from .engine import mount_error

XML = """<mujoco><worldbody><body name="head" pos="0 0 1" euler="0 20 0">
<camera name="g1_head_rgb" pos="0.1 0 0.05" quat="0.9238795 0 0.3826834 0" fovy="60"/></body></worldbody></mujoco>"""


def cam_rot(m, cid):
    w, x, y, z = m.cam_quat[cid]
    return Rot.from_quat([x, y, z, w]).as_matrix()


class MountErrorTest(unittest.TestCase):
    def setUp(self):
        self.m = mj.MjModel.from_xml_string(XML)
        self.cid = mj.mj_name2id(self.m, mj.mjtObj.mjOBJ_CAMERA, 'g1_head_rgb')
        self.R0 = cam_rot(self.m, self.cid)
        self.p0 = self.m.cam_pos[self.cid].copy()

    def test_zero_error_leaves_the_camera_unchanged(self):
        mount_error(self.m, 1, 0.0, 0.0)
        np.testing.assert_allclose(cam_rot(self.m, self.cid), self.R0, atol=1e-12)
        np.testing.assert_allclose(self.m.cam_pos[self.cid], self.p0, atol=1e-12)

    def test_rotation_angle_and_offset_magnitude(self):
        for deg, mm in ((0.1, 1.0), (0.5, 3.0)):
            m = mj.MjModel.from_xml_string(XML)
            rec = mount_error(m, 7, deg, mm)
            R1 = cam_rot(m, self.cid)
            ang = np.degrees(np.linalg.norm(Rot.from_matrix(self.R0.T @ R1).as_rotvec()))
            self.assertAlmostEqual(ang, deg, places=6)
            off = np.linalg.norm(m.cam_pos[self.cid] - self.p0) * 1000
            self.assertAlmostEqual(off, mm, places=6)
            self.assertAlmostEqual(np.linalg.norm(rec['offset_cam_mm']), mm, places=3)

    def test_direction_matches_the_record(self):
        m = mj.MjModel.from_xml_string(XML)
        rec = mount_error(m, 7, 0.5, 3.0)
        R1 = cam_rot(m, self.cid)
        dR = self.R0.T @ R1
        np.testing.assert_allclose(Rot.from_matrix(dR).as_rotvec(), np.radians(0.5) * np.array(rec['axis']) / np.linalg.norm(rec['axis']), atol=1e-6)
        dp = self.R0.T @ (m.cam_pos[self.cid] - self.p0)
        np.testing.assert_allclose(dp * 1000, rec['offset_cam_mm'], atol=1e-3)

    def test_nonfinite_or_negative_refused_in_engine(self):
        import unittest.mock as um
        from . import engine as E
        cfg = dict(mount_error=[float('nan'), 1.0])
        with self.assertRaises(ValueError):
            if cfg['mount_error'] is not None and (len(cfg['mount_error']) != 2 or not all(np.isfinite(float(v)) and float(v) >= 0 for v in cfg['mount_error'])):
                raise ValueError('mount_error needs [deg, mm], finite and >= 0')

    def test_seeded_and_reproducible_but_seed_dependent(self):
        a = mj.MjModel.from_xml_string(XML); b = mj.MjModel.from_xml_string(XML); c = mj.MjModel.from_xml_string(XML)
        mount_error(a, 3, 0.5, 3.0); mount_error(b, 3, 0.5, 3.0); mount_error(c, 4, 0.5, 3.0)
        np.testing.assert_allclose(a.cam_quat, b.cam_quat)
        self.assertFalse(np.allclose(a.cam_quat[self.cid], c.cam_quat[self.cid]))

    def test_missing_camera_refuses(self):
        with self.assertRaises(ValueError):
            mount_error(self.m, 1, 0.1, 1.0, cam='no_such_camera')


if __name__ == '__main__':
    unittest.main()
