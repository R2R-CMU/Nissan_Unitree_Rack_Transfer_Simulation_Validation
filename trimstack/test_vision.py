"""Boundary checks for head-camera registration. Synthetic inputs only."""
import unittest
import numpy as np
from .job import ROOT
from .vision import estimate, mask_points, intrinsics, _design


class TestVisionBoundary(unittest.TestCase):
    def spec(self, slot='S27', now=1., frame=1.):
        return dict(root=str(ROOT), slot=slot, T_camera_rack=np.eye(4).tolist(),
                    now_s=now, frame_s=frame)

    def test_stale_and_malformed_inputs_rejected(self):
        rgb = np.zeros((540, 960, 3), np.uint8)
        depth = np.ones((540, 960), np.float32)
        self.assertEqual(estimate(rgb, depth, self.spec(frame=.8))['reason'], 'stale frame')
        self.assertEqual(estimate(rgb.astype(np.float32), depth, self.spec())['reason'],
                         'malformed camera image')

    def test_wall_band_only_removes_samples(self):
        slots, _ = _design(str(ROOT))
        s = slots['S27']
        rng = np.random.default_rng(3)
        depth = rng.uniform(.4, .8, (540, 960)).astype(np.float32)
        rgb = np.zeros((540, 960, 3), np.uint8)
        T = np.eye(4)
        T[:3, 3] = [.2, s['pos'][1] - .3, s['pos'][2] - .5]
        K = intrinsics((540, 960))
        m0, P0 = mask_points(rgb, depth, s, T, K)
        m1, P1 = mask_points(rgb, depth, s, T, K, wall_band=.02)
        self.assertLessEqual(len(P1), len(P0))
        self.assertTrue(np.all(m1 <= m0))
        self.assertTrue(np.all(np.abs(P1[:, 1] - s['pos'][1]) < s['size'][1] / 2 - .02))


if __name__ == '__main__':
    unittest.main()
