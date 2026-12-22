"""Tests for trimstack/rack_register.py (NOTES 39bn). Static, geometry and convergence checks always run; the
leakage check needs TRIM_ROOT (robot XML), a dumped frame bundle (LEAK_BUNDLE, npz from the study driver with its
truth sidecar) and an EGL renderer, and is skipped otherwise.

Run: PYTHONPATH=. MUJOCO_GL=egl TRIM_ROOT=... python -B -m unittest trimstack.test_rack_register
"""
import inspect
import json
import os
import re
import subprocess
import sys
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import rack_register as rr

SRC = Path(rr.__file__)
ROOT = Path(__file__).resolve().parents[1]
FORBIDDEN = ('segmentation', 'truth', 'true_', 'rack_log', 'posture_evaluation', 'g1_free', 'part_S', 'target_',
             'sensor_variant', 'scramble', 'hidden', 'oracle', 'odometry', 'odo', 'sim_state')


def _code_only(text):
    text = re.sub(r'""".*?"""', '', text, flags=re.S)
    return re.sub(r'#[^\n]*', '', text)


class Signature(unittest.TestCase):
    def test_entry_point_takes_no_simulator_or_truth(self):
        params = list(inspect.signature(rr.register_base).parameters)
        self.assertEqual(params, ['frames', 'rack', 'robot', 'stand_m', 'thresholds', 'y_cmd_m', 'calibration',
                                  'min_frames'])

    def test_frame_fields(self):
        self.assertEqual(set(rr.Frame.__dataclass_fields__), {'depth', 'joints', 'height_m', 'roll_rad', 'pitch_rad',
                                                              'hand_T_part'})

    def test_no_surface_tree_or_fitted_constant(self):
        code = _code_only(SRC.read_text())
        self.assertNotIn('surface_tree', code)
        self.assertNotIn('cKDTree', code)

    def test_source_has_no_truth_or_rack_names(self):
        hits = [t for t in FORBIDDEN if t in _code_only(SRC.read_text())]
        self.assertEqual(hits, [])

    def test_thresholds_are_a_priori_values(self):
        t = rr.DEFAULT_THRESHOLDS
        self.assertEqual((t.r_max_m, t.f_min, t.sig_x_max_m, t.sig_y_max_m, t.sig_yaw_max_deg, t.d_xy_m, t.d_yaw_deg,
                          t.m_alias), (0.003, 0.5, 0.005, 0.0025, 0.2, 0.003, 0.3, 0.05))


class Geometry(unittest.TestCase):
    def test_level_quat_matches_simulator_composition(self):
        roll, pitch = np.radians(2.5), np.radians(-1.5)
        q = rr._level_quat(roll, pitch)       # wxyz
        R_ours = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
        R_sim = Rotation.from_euler('xyz', [roll, pitch, 0.]).as_matrix()   # extrinsic xyz: Rz Ry Rx
        np.testing.assert_allclose(R_ours, R_sim, atol=1e-12)

    def test_raycast_hits_front_face_with_outward_normal(self):
        rack = rr.Rack(centres=np.array([[1.0, 0., 0.]]), halves=np.array([[0.1, 0.5, 0.5]]))
        O = np.zeros(3)
        D = np.array([[1., 0., 0.], [1., 0.6, 0.]])
        t, n = rr.raycast(rack, O, D)
        self.assertAlmostEqual(t[0], 0.9)
        np.testing.assert_allclose(n[0], [-1., 0., 0.])
        self.assertTrue(np.isinf(t[1]))

    def test_box_distance(self):
        rack = rr.Rack(centres=np.array([[0., 0., 0.]]), halves=np.array([[0.1, 0.1, 0.1]]))
        d = rr._box_dist(np.array([[0.13, 0., 0.], [0.1, 0., 0.], [0., 0., 0.05]]), rack)
        np.testing.assert_allclose(d, [0.03, 0., 0.05], atol=1e-12)

    def test_rz_is_yaw_about_world_z(self):
        R = rr._rz(np.radians(30.))
        np.testing.assert_allclose(R @ np.array([1., 0., 0.]), [np.cos(np.radians(30.)), np.sin(np.radians(30.)), 0.],
                                   atol=1e-12)


def _synthetic_rack():
    """A front plane with a lateral divider and two side panels (normals along y), as box geometry."""
    C = [[0.41, -0.318, 1.17], [0.41, -0.459, 1.17], [0.41, -0.177, 0.9], [0.41, -0.9, 0.9], [0.41, -0.6, 0.45],
         [0.9, -0.6, 0.45]]
    H = [[0.41, 0.003, 0.14], [0.41, 0.003, 0.14], [0.41, 0.003, 0.14], [0.41, 0.0095, 0.5], [0.41, 0.426, 0.003],
         [0.003, 0.426, 0.45]]
    return rr.Rack(centres=np.array(C), halves=np.array(H))


def _rays(rack, theta, h, n=1500, seed=0):
    """Ideal level-frame rays aimed at the rack front plane (x = 0) and side faces from a camera at theta (no noise).
    Returns (O_L, D_L, z) with z the ray parameter of the first rack hit (depth consistent with the rack)."""
    rng = np.random.default_rng(seed)
    cam_O_L = np.array([0.0, 0.0, 0.45])
    R = rr._rz(theta[2])
    b = np.array([theta[0], theta[1], h])
    O = b + R @ cam_O_L
    T = np.column_stack((np.full(n, 0.0), rng.uniform(-0.9, -0.2, n), rng.uniform(0.5, 1.35, n)))
    D = T - O
    D_L = D @ R
    t, _ = rr.raycast(rack, O, D_L @ R.T)
    fin = np.isfinite(t)
    return cam_O_L, D_L[fin], t[fin]


class Prior(unittest.TestCase):
    def test_commanded_lateral_origin_and_lattice_scan(self):
        self.assertAlmostEqual(rr.Y_CMD_M, -0.020)
        self.assertEqual(rr.PITCH_K_MAX, 6)
        self.assertAlmostEqual(rr.S_FLOOR, 0.10)
        self.assertAlmostEqual(rr.ODOMETRY_BOUND_M, 0.050)

    def test_coarse_grid_is_centred_on_commanded_lateral(self):
        rack = _synthetic_rack()
        truth = np.array([-0.5, -0.20, np.radians(-12.)])     # well outside the default grid (-0.02 +/- 0.10)
        O_L, D_L, z = _rays(rack, truth, 0.8)
        Pl = O_L + z[:, None] * D_L
        modes = rr._coarse(rack, Pl, 0.8, -0.5, -0.20)
        self.assertTrue(len(modes) >= 1)
        self.assertLess(abs(modes[0][1][1] - (-0.20)), 0.012)     # the grid is centred on the commanded y
        self.assertTrue(np.all(np.abs(np.array([m[1][1] for m in modes]) + 0.20) <= 0.1 + 1e-9))


class Convergence(unittest.TestCase):
    def test_gauss_newton_recovers_pose_from_offset_start(self):
        rack = _synthetic_rack()
        truth = np.array([-0.5, 0.02, np.radians(-12.)])
        O_L, D_L, z = _rays(rack, truth, 0.8)
        self.assertGreater(len(z), 200)
        start = truth + np.array([0.02, -0.015, np.radians(2.5)])
        th, conv, S = rr._refine(rack, start, [(O_L, D_L, z)], 0.8)
        self.assertIsNotNone(S)
        self.assertLess(abs(th[0] - truth[0]), 1e-3)
        self.assertLess(abs(th[1] - truth[1]), 1e-3)
        self.assertLess(abs(th[2] - truth[2]), np.radians(0.05))
        self.assertGreater(S['S'], 0.8)

    def test_alias_is_scored_lower_than_truth(self):
        rack = _synthetic_rack()
        truth = np.array([-0.5, 0.0, np.radians(-5.)])
        O_L, D_L, z = _rays(rack, truth, 0.8)
        _, _, S_true = rr._refine(rack, truth, [(O_L, D_L, z)], 0.8)
        _, _, S_alias = rr._refine(rack, truth + np.array([0., 0.141, 0.]), [(O_L, D_L, z)], 0.8)
        self.assertGreater(S_true['S'], S_alias['S'] + 0.05)

    def test_no_value_without_points(self):
        rack = _synthetic_rack()
        robot = rr.Robot(xml_path='/nonexistent.xml', camera='c', hand_body='h', held_body='p')
        frames = [rr.Frame(depth=np.zeros((270, 480), np.float32), joints=np.zeros(43), height_m=0.8,
                           roll_rad=0., pitch_rad=0.)] * 3
        with self.assertRaises(Exception):
            rr.register_base(frames, rack, robot, 0.0)     # a missing model is an error, never an estimate


@unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('MUJOCO_GL') == 'egl',
                     'needs TRIM_ROOT and an EGL renderer (head calibration round trip)')
class HeadCalibrationRoundTrip(unittest.TestCase):
    """Noise-free arm depth rendered at a known camera perturbation: the policy-side fit must recover it."""

    def test_recovers_known_extrinsic(self):
        from trimstack import head_calibration as hc
        root = Path(os.environ['TRIM_ROOT'])
        xml = root / 'g1_free.xml'
        saved = (hc.ENC_ZERO_RAD, hc.LINK_POS_M, hc.LINK_ROT_RAD, hc.ENC_NOISE_RAD)
        hc.ENC_ZERO_RAD, hc.LINK_POS_M, hc.LINK_ROT_RAD, hc.ENC_NOISE_RAD = 0., 0., 0., 0.
        try:
            arm = hc.ArmModel(xml)
            stance = np.zeros(43)
            poses = hc.sample_poses(arm, stance, 7, n_poses=12)   # 12 poses: 0.23 deg clean (30 poses: 0.12 deg)
            self.assertIsNotNone(poses)
            sens = hc.SensorSide(xml, 7, stance)
            caps = sens.capture_all(poses)
            obs = [hc._pose_obs(arm, p, stance, enc, depth) for (depth, enc), p in zip(caps, poses)]
            delta, conv, cov, rms, n_in = hc._fit(arm, obs, np.zeros(6))
            self.assertTrue(conv)
            e = hc.pose_error(hc._delta_X(arm.X_nom, delta), sens.X_true)
        finally:
            hc.ENC_ZERO_RAD, hc.LINK_POS_M, hc.LINK_ROT_RAD, hc.ENC_NOISE_RAD = saved
        self.assertLess(e['rot_deg'], 0.30)
        self.assertLess(e['trans_mm'], 1.5)     # 12 poses: 1.2 mm; 30 poses: 0.65 mm (clean case)


@unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('LEAK_BUNDLE') and os.environ.get('MUJOCO_GL') == 'egl',
                     'needs TRIM_ROOT, a dumped frame bundle (LEAK_BUNDLE) and an EGL renderer')
class Leakage(unittest.TestCase):
    """The child imports only the estimator. Its output must be accepted and identical whether the truth block is
    absent, present, or altered."""

    def _run(self, bundle):
        import tempfile
        d = tempfile.mkdtemp(prefix='leak_', dir=os.environ.get('LEAK_SCRATCH', tempfile.gettempdir()))
        p = Path(d) / 'bundle.json'
        p.write_text(json.dumps(bundle, sort_keys=True))
        out = subprocess.run([sys.executable, '-I', '-B', str(ROOT / 'validation' / 'insert_tail_study' /
                                                              'rack_register_child.py'), str(p)],
                             capture_output=True, text=True, timeout=600, env=dict(os.environ, PYTHONPATH=str(ROOT.parent)))
        self.assertEqual(out.returncode, 0, out.stderr[-2000:])
        return out.stdout

    def test_output_is_identical_with_truth_altered_or_removed(self):
        sys.path.insert(0, str(ROOT.parent))
        from validation.insert_tail_study import rack_register_study as rs
        import mujoco as mj
        root = Path(os.environ['TRIM_ROOT'])
        d = np.load(os.environ['LEAK_BUNDLE'])
        truth = json.load(open(os.environ['LEAK_BUNDLE'] + '.truth.json'))['truth']
        m = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
        rack = rs.rack_boxes(m)
        base = dict(npz=os.environ['LEAK_BUNDLE'], rack=dict(centres=rack.centres.tolist(), halves=rack.halves.tolist()),
                    robot_xml=str(root / 'g1_free.xml'), camera='g1_head_rgb', hand_body=rs.HAND_BODY,
                    held_body=rs.PART_BODY, stand=float(d['stand']))
        with_truth = dict(base, truth=truth)
        altered = dict(base, truth=dict(x=truth['x'] + 1., y=-9., yaw=3.))
        a = self._run(with_truth)
        b = self._run(altered)
        c = self._run(base)
        self.assertEqual(a, b)
        self.assertEqual(a, c)
        self.assertIn('"ok": true', a)


if __name__ == '__main__':
    unittest.main()
