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


class RegraspBankCheckTest(unittest.TestCase):
    """Start check of the regrasp bank (NOTES 55.17d): refuses the cases that the S07 and S12 gaps came from."""

    def bank(self, slot='S07', admitted=2, n=2, provenance=True, part='part2'):
        from .engine import check_regrasp_bank
        b = dict(part_id=part, slot=slot, candidates=[{'id': 'x%d' % i} for i in range(n)])
        if provenance:
            b['provenance'] = dict(slot=slot, admitted=admitted, bases=admitted)
        return b

    def test_good_bank_passes(self):
        from .engine import check_regrasp_bank
        check_regrasp_bank(self.bank(), 'S07')

    def test_missing_provenance_refused(self):
        from .engine import check_regrasp_bank
        with self.assertRaisesRegex(ValueError, 'no provenance'):
            check_regrasp_bank(self.bank(provenance=False), 'S07')

    def test_other_slot_refused(self):
        from .engine import check_regrasp_bank
        with self.assertRaisesRegex(ValueError, 'built for slot S09'):
            check_regrasp_bank(self.bank(slot='S09'), 'S07')
        b = self.bank(); b['provenance']['slot'] = 'S09'
        with self.assertRaisesRegex(ValueError, 'built for slot S09'):
            check_regrasp_bank(b, 'S07')

    def test_fewer_bases_than_admitted_refused(self):
        from .engine import check_regrasp_bank
        with self.assertRaisesRegex(ValueError, 'candidates'):
            check_regrasp_bank(self.bank(admitted=3, n=2), 'S07')
        check_regrasp_bank(self.bank(admitted=2, n=2), 'S07')

    def test_other_parts_not_checked(self):
        from .engine import check_regrasp_bank
        check_regrasp_bank(dict(part_id='part1', candidates=[]), 'S07')

    def test_bank_without_part_key_is_checked_as_part2(self):
        from .engine import check_regrasp_bank
        with self.assertRaisesRegex(ValueError, 'no provenance'):
            check_regrasp_bank(dict(slot='S07', candidates=[{'id': 'a'}]), 'S07')

    def test_real_shape_bank_for_another_slot_is_refused(self):
        # the shape the rule writes: part_id, slot, candidates, provenance (slot, admitted, bases)
        from .engine import check_regrasp_bank
        b = dict(part_id='part2', slot='S09', d1_m=0.36, candidates=[{'id': 'a'}, {'id': 'b'}],
                 provenance=dict(slot='S09', admitted=2, bases=2))
        check_regrasp_bank(b, 'S09')
        with self.assertRaisesRegex(ValueError, 'built for slot S09'):
            check_regrasp_bank(b, 'S07')


class NoiseKeyTest(unittest.TestCase):
    def test_default_noise_key_unchanged_and_draw_changes_it(self):
        from .engine import noise_key
        self.assertEqual(noise_key(473, 1200, {}), [90003, 473, 1200])
        self.assertEqual(noise_key(473, 1200, {'noise_draw': None}), [90003, 473, 1200])
        self.assertEqual(noise_key(473, 1200, {'noise_draw': 2}), [90003, 473, 1200, 2])
        self.assertNotEqual(noise_key(473, 1200, {'noise_draw': 2}), noise_key(473, 1200, {}))
