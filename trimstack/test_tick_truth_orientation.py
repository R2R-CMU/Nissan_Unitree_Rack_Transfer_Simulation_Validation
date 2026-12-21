"""Tick truth (evaluation only): quaternion in columns 7:11 and roll, pitch, yaw in columns 11:14; no policy module reads them."""
import pathlib
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from .truth_orient import quat_to_rpy

ROOT = pathlib.Path(__file__).resolve().parent
POLICY_FILES = ('navigation.py', 'carry.py', 'policy.py', 'locomotion.py', 'transfer_place.py', 'insert_plan.py',
                'carry_plan.py', 'sensor_contract.py', 'place_base_gate.py', 'motion.py', 'inhand.py',
                'dock_seq.py', 'approach.py', 'dock_reach_gate.py', 'band_check.py', 'window_band.py')
FORBIDDEN = ('tick_truth', 'tick_truth.npz', 'truth_orient', 'quat_to_rpy')


def _quat_wxyz(rot):
    x, y, z, w = rot.as_quat()
    return np.array([w, x, y, z])


class TickTruthOrientationTests(unittest.TestCase):
    def test_engine_writes_quaternion_then_rpy_after_existing_columns(self):
        src = (ROOT / 'engine.py').read_text()
        self.assertIn('d.qpos[3],d.qpos[4],d.qpos[5],d.qpos[6]', src)
        self.assertIn('+list(quat_to_rpy(d.qpos[3:7]))', src)

    def test_policy_modules_do_not_read_tick_truth_or_orientation(self):
        for name in POLICY_FILES:
            text = (ROOT / name).read_text()
            for token in FORBIDDEN:
                self.assertNotIn(token, text, (name, token))

    def test_rpy_identity_is_zero(self):
        self.assertEqual(quat_to_rpy([1, 0, 0, 0]), (0.0, 0.0, 0.0))

    def test_yaw_only(self):
        q = _quat_wxyz(Rotation.from_euler('z', 0.3))
        roll, pitch, yaw = quat_to_rpy(q)
        self.assertAlmostEqual(yaw, 0.3, places=9)
        self.assertAlmostEqual(roll, 0.0, places=9)
        self.assertAlmostEqual(pitch, 0.0, places=9)

    def test_roll_and_pitch_recovered(self):
        q = _quat_wxyz(Rotation.from_euler('ZYX', [-0.2, 0.1, 0.05]))   # yaw, pitch, roll
        roll, pitch, yaw = quat_to_rpy(q)
        self.assertAlmostEqual(roll, 0.05, places=9)
        self.assertAlmostEqual(pitch, 0.1, places=9)
        self.assertAlmostEqual(yaw, -0.2, places=9)


if __name__ == '__main__':
    unittest.main()
