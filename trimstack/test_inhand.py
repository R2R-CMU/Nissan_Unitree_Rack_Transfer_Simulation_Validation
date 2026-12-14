"""Refusal paths of the in-hand estimator need no physics run."""
import unittest
import numpy as np
from .inhand import estimate_in_hand, refused
from .job import ROOT
from .policy import cad_path
from .vision import _design


class TestInHand(unittest.TestCase):
    def test_refusals(self):
        root = ROOT
        slots, _ = _design(str(root.resolve()))
        path = cad_path(root, 'S13')
        prior = np.eye(4)
        depth = np.ones((540, 960), np.float32)
        joints = np.zeros(43)
        stale = estimate_in_hand(root, 'g1_head_rgb', depth, joints, prior, path, .3)
        self.assertFalse(stale['ok'])
        self.assertEqual(stale['reason'], 'stale frame')
        empty = estimate_in_hand(root, 'g1_head_rgb', np.zeros((540, 960), np.float32), joints, prior, path, .01)
        self.assertFalse(empty['ok'])
        self.assertEqual(empty['reason'], 'no visible surface')
        self.assertEqual(refused('wrist_cam', 'outside hold phase')['reason'], 'outside hold phase')
        with self.assertRaises(ValueError):
            estimate_in_hand(root, 'not_a_camera', depth, joints, prior, path, .01)


if __name__ == '__main__':
    unittest.main()
