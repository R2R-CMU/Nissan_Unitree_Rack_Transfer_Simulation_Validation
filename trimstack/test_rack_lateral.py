"""Tests for the rack-wall lateral fit (trimstack/rack_lateral.py, dev flag lateral_walls; NOTES 54).

Synthetic rack: vertical wall plates at fixed lateral positions, seen from a camera that looks along the rack depth.
The depth image is ray-cast from the true camera pose; the guessed pose differs by a known lateral error. The fit must
recover that error (after the face term and RESID_M) within a millimetre, refuse a rack with too few walls, and refuse
when the walls do not agree.
"""
import unittest

import numpy as np

from . import rack_lateral as RL

FOCAL = 700.
H, W = 540, 960
K = np.array([[FOCAL, 0, (W - 1) / 2], [0, FOCAL, (H - 1) / 2], [0, 0, 1.]])
THICK = .006
Y_WALLS = np.array([.177, .318, .459, .600, .741, .882, 1.023])
Z_WINDOW = (.60, 1.35)
X_BACK = .824


def _camera(cam_centre_rack):
    """Rack-to-camera rotation (camera x right, y down, z forward) for a camera looking along rack +x."""
    # camera z (forward) = rack +x; camera x = rack -y; camera y = rack -z
    R = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = -R @ np.asarray(cam_centre_rack, float)
    return T


def _render(T_true, walls_y=Y_WALLS, seed=None):
    """Depth image of the walls from the true camera pose: ray-cast each pixel against the visible wall faces."""
    R = T_true[:3, :3]
    c = -R.T @ T_true[:3, 3]                         # camera centre, rack frame
    v, u = np.mgrid[0:H, 0:W]
    dc = np.column_stack([((u - K[0, 2]) / K[0, 0]).ravel(), ((v - K[1, 2]) / K[1, 1]).ravel(), np.ones(H * W)])
    dr = dc @ R                                       # ray directions, rack frame (R^T applied row-wise)
    depth = np.full(H * W, np.inf)
    for y in walls_y:
        face = y + .5 * THICK * (1. if c[1] > y else -1.)
        with np.errstate(divide='ignore', invalid='ignore'):
            s = (face - c[1]) / dr[:, 1]          # depth along the ray (z-depth equals s since dc has z = 1)
        p = c[None, :] + s[:, None] * dr
        ok = (s > .05) & (p[:, 0] > .0) & (p[:, 0] < X_BACK) & (p[:, 2] > Z_WINDOW[0]) & (p[:, 2] < Z_WINDOW[1])
        depth = np.where(ok & (s < depth), s, depth)
    depth = depth.reshape(H, W)
    if seed is not None:
        rng = np.random.default_rng(seed)
        depth = depth + rng.normal(0, .0007, depth.shape)
    return depth.astype(np.float32)


def _walls():
    return dict(y=Y_WALLS, t=np.full(len(Y_WALLS), THICK), x=(.03, .80), z=Z_WINDOW)


class RackLateralTests(unittest.TestCase):

    def test_recovers_guess_error(self):
        cam = np.array([-.5, 1.05, 1.0])
        T_true = _camera(cam)
        depth = _render(T_true, seed=3)
        for err in (-.012, .0, .015):
            T_guess = _camera(cam + np.array([0., err, 0.]))  # the guessed camera is displaced by err in y
            fit = RL.fit_walls(depth, K, T_guess, _walls())
            self.assertTrue(fit['ok'], fit['reason'])
            # e = guessed minus true; the synthetic walls carry no empirical residual, so e = err - RESID_M
            self.assertAlmostEqual(fit['e_m'], err - RL.RESID_M, delta=.0015)
            self.assertGreaterEqual(fit['walls'], 3)
            self.assertLess(fit['spread_mm'], 1.5)

    def test_camera_between_walls(self):
        # the walls are seen from both sides: the face term must be applied per wall, or the walls disagree
        cam = np.array([-.5, .67, 1.0])
        T_true = _camera(cam)
        depth = _render(T_true, seed=5)
        fit = RL.fit_walls(depth, K, _camera(cam), _walls())
        self.assertTrue(fit['ok'], fit['reason'])
        self.assertLess(fit['spread_mm'], 1.5)
        self.assertAlmostEqual(fit['e_m'], -RL.RESID_M, delta=.0015)

    def test_refuses_without_walls(self):
        T = _camera([-.5, 1.05, 1.0])
        fit = RL.fit_walls(_render(T), K, T, None)
        self.assertFalse(fit['ok'])
        self.assertEqual(fit['reason'], 'no rack walls in the model')

    def test_refuses_insufficient_points(self):
        T = _camera([-.5, 1.05, 1.0])
        fit = RL.fit_walls(np.full((H, W), np.nan, np.float32), K, T, _walls())
        self.assertFalse(fit['ok'])
        self.assertEqual(fit['reason'], 'insufficient wall points')

    def test_spacing_is_the_model_pitch(self):
        self.assertAlmostEqual(RL.spacing(Y_WALLS), .141, places=3)


if __name__ == '__main__':
    unittest.main()
