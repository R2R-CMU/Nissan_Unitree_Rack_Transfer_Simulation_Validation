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


def _render(T_true, walls_y=Y_WALLS, seed=None, standoff=0., false_planes=()):
    """Depth image of the walls from the true camera pose: ray-cast each pixel against the visible wall faces.
    The visible face of a wall sits THICK/2 + standoff from its centre, towards the camera (standoff = 0 is the
    legacy synthetic frame). false_planes: extra lateral planes (absolute y) that the ray can also hit."""
    R = T_true[:3, :3]
    c = -R.T @ T_true[:3, 3]                         # camera centre, rack frame
    v, u = np.mgrid[0:H, 0:W]
    dc = np.column_stack([((u - K[0, 2]) / K[0, 0]).ravel(), ((v - K[1, 2]) / K[1, 1]).ravel(), np.ones(H * W)])
    dr = dc @ R                                       # ray directions, rack frame (R^T applied row-wise)
    depth = np.full(H * W, np.inf)
    faces = [y + (THICK / 2 + standoff) * (1. if c[1] > y else -1.) for y in walls_y] + list(false_planes)
    for face in faces:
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

    def test_visible_face_between_walls(self):
        # camera between walls, faces at the signed stand-off the option predicts: the error is recovered with no
        # separate residual subtraction, and the walls agree
        cam = np.array([-.5, .67, 1.0])
        depth = _render(_camera(cam), seed=7, standoff=RL.RESID_M)
        for err in (-.012, .0, .015):
            fit = RL.fit_walls(depth, K, _camera(cam + np.array([0., err, 0.])), _walls(), visible_face=True)
            self.assertTrue(fit['ok'], fit['reason'])
            self.assertAlmostEqual(fit['e_m'], err, delta=.0015)
            self.assertLess(fit['spread_mm'], 1.5)

    def test_visible_face_legacy_frame_between_walls_is_refused(self):
        # a frame with faces at t/2 (no stand-off) read by the option: the walls differ by the stand-off in sign-
        # dependent amounts, so the walls disagree and the fit refuses rather than reporting a wrong error
        cam = np.array([-.5, .67, 1.0])
        depth = _render(_camera(cam), seed=8, standoff=0.)
        fit = RL.fit_walls(depth, K, _camera(cam), _walls(), visible_face=True)
        self.assertFalse(fit['ok'])
        self.assertEqual(fit['reason'], 'walls disagree')

    def test_visible_face_one_sided_cannot_tell_stand_off_from_error(self):
        # one side seen: a constant stand-off is indistinguishable from a lateral error, so the option returns the
        # stand-off as an error of -RESID_M (documented limit; the stand-off has to be trusted, not measured here)
        cam = np.array([-.5, 1.05, 1.0])
        depth = _render(_camera(cam), seed=8, standoff=0.)
        fit = RL.fit_walls(depth, K, _camera(cam), _walls(), visible_face=True)
        self.assertTrue(fit['ok'], fit['reason'])
        self.assertAlmostEqual(fit['e_m'], -RL.RESID_M, delta=.0003)

    def test_visible_face_one_sided_matches_legacy(self):
        # camera beyond all walls: every wall is seen from the +y side (s = +1 for all), so the visible-face and legacy computations
        # use the same face term and must agree
        cam = np.array([-.5, 1.05, 1.0])
        depth = _render(_camera(cam), seed=9, standoff=RL.RESID_M)
        for err in (-.012, .0, .015):
            T_guess = _camera(cam + np.array([0., err, 0.]))
            a = RL.fit_walls(depth, K, T_guess, _walls(), visible_face=True)
            b = RL.fit_walls(depth, K, T_guess, _walls())
            self.assertTrue(a['ok'], a['reason'])
            self.assertAlmostEqual(a['e_m'], err, delta=.0015)
            self.assertAlmostEqual(a['e_m'], b['e_m'], delta=.0003)

    def test_false_surface_both_sides_rejected_by_the_sign(self):
        # a second lateral surface 43 mm from every wall centre (the S11 and S12 case), with the walls seen from both
        # sides. The legacy fit locks onto it and refuses; the visible-face fit returns the true error (the sign
        # breaks the constant-offset lock because the walls on the two sides predict opposite faces).
        cam = np.array([-.5, .67, 1.0])
        depth = _render(_camera(cam), seed=10, standoff=RL.RESID_M, false_planes=Y_WALLS + .043)
        legacy = RL.fit_walls(depth, K, _camera(cam), _walls())
        self.assertFalse(legacy['ok'])
        self.assertEqual(legacy['reason'], 'walls disagree')
        fit = RL.fit_walls(depth, K, _camera(cam), _walls(), visible_face=True)
        self.assertTrue(fit['ok'], fit['reason'])
        self.assertAlmostEqual(fit['e_m'], 0., delta=.0015)

    def test_false_surface_one_sided_refused_by_the_period_guard(self):
        # one side seen: the same false surface is not separated by the sign. Both computations lock onto the 43 mm
        # offset and are refused by the period guard, because 43 mm exceeds pitch/2 - AMBIG_MARGIN_M (40.5 mm). A
        # false surface at a smaller offset would not be refused this way (documented limit).
        cam = np.array([-.5, 1.05, 1.0])
        depth = _render(_camera(cam), seed=11, standoff=RL.RESID_M, false_planes=Y_WALLS + .043)
        for vis in (False, True):
            fit = RL.fit_walls(depth, K, _camera(cam), _walls(), visible_face=vis)
            self.assertFalse(fit['ok'])
            self.assertEqual(fit['reason'], 'period ambiguous')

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

    def test_visible_face_uses_the_plates_of_the_points_height(self):
        # a wall whose outer plate is thick low down (7.5 mm, z 0.5 to 0.7) and thin higher up (6 mm, z 0.9 to 1.1):
        # points at each height take the outer face of the plates of that band, not the merged maximum
        walls = dict(y=np.array([.5]), t=np.array([.0075]),
                     plates=[np.array([[.5, .0075, .5, .7], [.5, .006, .9, 1.1]])])
        self.assertAlmostEqual(RL._visible_face(walls, 0, .5, 1., .6), .00375 + RL.RESID_M, places=6)
        self.assertAlmostEqual(RL._visible_face(walls, 0, .5, 1., 1.0), .003 + RL.RESID_M, places=6)
        self.assertAlmostEqual(RL._visible_face(walls, 0, .5, -1., 1.0), -(.003 + RL.RESID_M), places=6)

    def test_visibility_rule_refuses_the_one_sided_lock(self):
        # NOTES 55.9: the reviewer's lock (camera between the -y walls and the false planes 20 mm from them). The
        # present fit accepts a 15.1 mm error; with the visibility rule the fit must refuse or return the truth.
        cam = np.array([-.5, .81, 1.0])
        false = [y + .020 for y in Y_WALLS if y < .81]
        depth = _render(_camera(cam), seed=3, standoff=RL.RESID_M, false_planes=false)
        present = RL.fit_walls(depth, K, _camera(cam), _walls(), visible_face=True)
        self.assertTrue(present['ok'])
        self.assertGreater(abs(present['e_m']), .012)            # the wrong lock the rule is for
        fit = RL.fit_walls(depth, K, _camera(cam), _walls(), visible_face=True, visibility_check=True)
        self.assertFalse(fit['ok'])
        self.assertIn(fit['reason'], ('lock ambiguous', 'face not confirmed'))

    def test_visibility_rule_accepts_clean_views(self):
        for cam, name in ((np.array([-.5, .67, 1.0]), 'between'), (np.array([-.5, 1.05, 1.0]), 'one-sided')):
            depth = _render(_camera(cam), seed=12, standoff=RL.RESID_M)
            for err in (-.012, .0, .012):
                fit = RL.fit_walls(depth, K, _camera(cam + np.array([0., err, 0.])), _walls(), visible_face=True,
                                   visibility_check=True)
                self.assertTrue(fit['ok'], name + ' ' + fit['reason'])
                self.assertAlmostEqual(fit['e_m'], err, delta=.0015)

    def test_visibility_rule_needs_the_visible_face_mode(self):
        cam = np.array([-.5, .67, 1.0])
        with self.assertRaises(ValueError):
            RL.fit_walls(_render(_camera(cam)), K, _camera(cam), _walls(), visibility_check=True)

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
