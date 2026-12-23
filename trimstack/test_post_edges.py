"""Tests for the post-edge face measure. Recorded-run tests need REST_FEET_RUN (transit run dir with end_sensor.npz,
trajectory.npz and the scene) and TRIM_ROOT (approach model root). Truth (final_qpos) is used only for the comparison."""
import os
import pathlib
import unittest

import numpy as np

from trimstack import post_edges as PE

RUN = os.environ.get('REST_FEET_RUN')
ROOT = pathlib.Path(os.environ['TRIM_ROOT']) if os.environ.get('TRIM_ROOT') else None


def _scene_model(path):
    import re
    import mujoco as mj
    with open(path) as fh:
        xml = fh.read()

    def fix(match):
        if os.path.exists(match[1]):
            return match[0]
        for base in (str(ROOT), os.path.dirname(path)):
            cand = os.path.join(base, match[1])
            if os.path.exists(cand):
                return 'file="%s"' % cand
        return match[0]
    xml = re.sub(r'file="(?!/)([^"]*)"', fix, xml)
    return mj.MjModel.from_xml_string(xml)


def _truth():
    import mujoco as mj
    m = _scene_model(os.path.join(RUN, 'scene.xml'))
    d = mj.MjData(m)
    q = np.array(np.load(os.path.join(RUN, 'trajectory.npz'))['final_qpos'], float)
    d.qpos[:] = q
    mj.mj_forward(m, d)
    return m, q


@unittest.skipUnless(RUN and ROOT, 'REST_FEET_RUN and TRIM_ROOT needed')
class RecordedFace(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m, cls.q = _truth()
        cls.depth = np.load(os.path.join(RUN, 'end_sensor.npz'))['depth']
        from scipy.spatial.transform import Rotation
        w, x, y, z = cls.q[3:7]
        cls.yaw_deg = float(Rotation.from_quat([x, y, z, w]).as_euler('ZYX', degrees=True)[0])
        cls.args = dict(range_fit=-cls.q[0], lat_fit=cls.q[1], yaw_fit=cls.yaw_deg, q_joints=cls.q[7:],
                        imu_wxyz=cls.q[3:7])

    def test_truth_pose_measures_e1_within_1mm(self):
        r = PE.measure_post_edges(self.m, self.depth, **self.args)
        self.assertEqual(r['status'], 'ok', r.get('reason'))
        self.assertLess(abs(r['lat'] - self.q[1]), 1e-3)
        self.assertEqual(r['bands']['upper']['status'], 'ok')
        self.assertEqual(r['bands']['lower']['status'], 'ok')

    def test_shifted_pose_is_measured_back_to_truth(self):
        for sh in (0.024, -0.024, 0.07, -0.07, -0.095):
            r = PE.measure_post_edges(self.m, self.depth, **{**self.args, 'lat_fit': self.q[1] + sh})
            self.assertEqual(r['status'], 'ok', r.get('reason'))
            self.assertLess(abs(r['lat'] - self.q[1]), 2e-3, 'shift %g' % sh)

    def test_e1_deleted_is_refused(self):
        P, ok = PE.face_points(self.m, self.depth, **self.args)
        cut = ok & (P[..., 1] > -0.157) & (P[..., 1] < -0.143)
        r = PE.measure_post_edges(self.m, np.where(cut, 0.0, self.depth), **self.args)
        self.assertEqual(r['status'], 'refused')
        self.assertIn('width', r['reason'])

    def test_arm_over_e2_is_refused(self):
        P, ok = PE.face_points(self.m, self.depth, **self.args)
        cut = ok & (P[..., 1] < -0.165)
        r = PE.measure_post_edges(self.m, np.where(cut, 0.0, self.depth), **self.args)
        self.assertEqual(r['status'], 'refused')
        self.assertIn('width', r['reason'])

    def test_one_band_wrong_width_refuses_the_measure(self):
        P, ok = PE.face_points(self.m, self.depth, **self.args)
        z = P[..., 2]
        cut = ok & (P[..., 1] > -0.157) & (P[..., 1] < -0.143) & (z > PE.UPPER_Z[0]) & (z < PE.UPPER_Z[1])
        r = PE.measure_post_edges(self.m, np.where(cut, 0.0, self.depth), **self.args)
        self.assertEqual(r['status'], 'refused')
        self.assertIn('width', r['reason'])
        self.assertIsNone(r['lat'])

    def test_fit_far_off_is_refused(self):
        r = PE.measure_post_edges(self.m, self.depth, **{**self.args, 'lat_fit': self.q[1] + 0.115})
        self.assertEqual(r['status'], 'refused')
        self.assertIsNone(r['lat'])
        self.assertIn('width', r['reason'])

    def test_lower_band_refuses_beyond_about_90_mm_shift(self):
        # at +0.095 m the lower band's far end moves about 7 mm, so the width check refuses (fail-safe, outside the 58 mm window)
        r = PE.measure_post_edges(self.m, self.depth, **{**self.args, 'lat_fit': self.q[1] + 0.095})
        self.assertEqual(r['status'], 'refused')
        self.assertIsNone(r['lat'])

    def test_source_post_match_is_refused(self):
        r = PE.measure_post_edges(self.m, self.depth, **{**self.args, 'lat_fit': self.q[1] - 0.33})
        self.assertEqual(r['status'], 'refused')
        self.assertIsNone(r['lat'])

    def test_lower_band_hidden_refuses(self):
        P, ok = PE.face_points(self.m, self.depth, **self.args)
        z = P[..., 2]
        cut = ok & (z > PE.LOWER_Z[0]) & (z < PE.LOWER_Z[1])
        r = PE.measure_post_edges(self.m, np.where(cut, 0.0, self.depth), **self.args)
        self.assertEqual(r['status'], 'refused')
        self.assertIn('band not visible', r['reason'])
        self.assertIn('rows', r)


if __name__ == '__main__':
    unittest.main()
