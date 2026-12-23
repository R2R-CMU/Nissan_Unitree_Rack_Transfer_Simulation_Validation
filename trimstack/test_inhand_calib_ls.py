"""Tests for the least-squares wrist calibration (no truth enters the fit; truth appears only in the test)."""
import inspect
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import inhand_calib_ls as CL


def _synthetic(n_poses=30, seed=0, noise_px=0.0):
    rng = np.random.default_rng(seed)
    K = np.array([[700., 0., 479.5], [0., 700., 269.5], [0., 0., 1.]])
    X_true = CL._pose(Rotation.from_rotvec([0.01, -0.02, 0.005]).as_matrix(), [0.002, -0.001, 0.04])
    B = CL._pose(Rotation.from_rotvec([0.3, 0.1, -0.2]).as_matrix(), [0.55, -0.05, 0.9])
    obj = rng.uniform(-0.05, 0.05, (24, 3))
    W, UV, OBJ, C = [], [], [], []
    while len(W) < n_poses:
        Wi = CL._pose(Rotation.from_rotvec(rng.normal(0, 0.25, 3)).as_matrix(), 0.5 + rng.normal(0, 0.05, 3))
        Cam = CL._inv(Wi @ X_true)                      # base to camera
        Cb = Cam @ B                                    # board to camera
        Pc = (Cb @ np.column_stack([obj, np.ones(len(obj))]).T)[:3].T
        if np.any(Pc[:, 2] <= 0.1):
            continue
        uv = (K @ Pc.T).T
        uv = uv[:, :2] / uv[:, 2:3] + rng.normal(0, noise_px, (len(obj), 2))
        W.append(Wi); UV.append(uv); OBJ.append(obj); C.append(Cb)
    return K, X_true, B, W, UV, OBJ, C


class LeastSquaresCalibrationTest(unittest.TestCase):
    def test_noise_free_recovers_mounting_from_perturbed_start(self):
        K, X_true, B, W, UV, OBJ, C = _synthetic(noise_px=0.0)
        X0 = X_true @ CL._pose(Rotation.from_rotvec([0.004, 0.0, -0.003]).as_matrix(), [0.001, 0.0, 0.0])
        B0 = CL.board_start(W, C, X_true)
        X, rms, ok = CL.ls_board_calibration(W, UV, OBJ, K, X0, B0)
        self.assertTrue(ok)
        self.assertLess(np.linalg.norm(X[:3, 3] - X_true[:3, 3]) * 1000, 1e-3)
        self.assertLess(np.degrees(np.linalg.norm(Rotation.from_matrix(X[:3, :3].T @ X_true[:3, :3]).as_rotvec())), 1e-3)
        self.assertLess(rms, 1e-6)

    def test_noisy_corners_error_is_small(self):
        K, X_true, B, W, UV, OBJ, C = _synthetic(n_poses=30, seed=3, noise_px=0.38)
        B0 = CL.board_start(W, C, X_true)
        X, rms, ok = CL.ls_board_calibration(W, UV, OBJ, K, X_true, B0)
        self.assertTrue(ok)
        self.assertLess(np.linalg.norm(X[:3, 3] - X_true[:3, 3]) * 1000, 2.0)

    def test_fit_uses_no_truth_argument(self):
        # The public functions take observations, intrinsics and start values only.
        params = list(inspect.signature(CL.ls_board_calibration).parameters)
        self.assertEqual(params, ['W', 'UV', 'OBJ', 'K', 'X0', 'B0'])
        self.assertEqual(list(inspect.signature(CL.board_start).parameters), ['W', 'C', 'X'])
        src = inspect.getsource(CL)
        for word in ('truth', 'X_true', 'simulat'):
            self.assertNotIn(word, src.split('"""')[-1])


if __name__ == '__main__':
    unittest.main()
