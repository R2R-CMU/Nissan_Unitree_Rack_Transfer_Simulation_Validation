"""Tests for the dock -> insert stage (TRIM_TRANSFER_PLACE, development only).

Run: python -m unittest trimstack.test_transfer_place -v
"""
import ast
import pathlib
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import transfer_place as tp

ROOT = pathlib.Path(__file__).resolve().parent
FORBIDDEN = ('truth', 'trajectory', 'evaluation', 'place_eval', 'carry_eval', 'insert_bench', 'part_adr', 'contact',
             'tactile', 'part_s15', 'qpos[part')


def _carry_methods():
    src = (ROOT / 'carry.py').read_text()
    tree = ast.parse(src)
    out = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.ClassDef) and node.name == 'Carry':
            for f in node.body:
                if isinstance(f, ast.FunctionDef) and f.name in ('_rack_heading', '_place_begin', '_place_reason', '_place_law'):
                    out[f.name] = ast.get_source_segment(src, f).lower()
    return out


class TestBaseEstimate(unittest.TestCase):
    def test_position_and_yaw(self):
        base = tp.base_estimate(0.4667, 0.0601, 0.02)
        self.assertAlmostEqual(base[0], -0.4667, places=9)
        self.assertAlmostEqual(base[1], 0.0601, places=9)
        self.assertAlmostEqual(base[2], tp.PLACE_BASE_Z, places=9)
        yaw = Rotation.from_quat([base[4], base[5], base[6], base[3]]).as_euler('ZYX')[0]
        self.assertAlmostEqual(yaw, 0.02, places=9)

    def test_zero_heading_is_identity_quaternion(self):
        base = tp.base_estimate(0.5, 0.0, 0.0)
        np.testing.assert_allclose(base[3:], [1., 0., 0., 0.], atol=1e-12)


class TestAttitude(unittest.TestCase):
    def test_level_quat_has_zero_yaw_and_given_roll_pitch(self):
        q = tp.level_quat(0.03, -0.05)
        yaw, pitch, roll = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_euler('ZYX')
        self.assertAlmostEqual(yaw, 0., places=12)
        self.assertAlmostEqual(pitch, -0.05, places=9)
        self.assertAlmostEqual(roll, 0.03, places=9)

    def test_imu_roll_pitch_ignores_yaw(self):
        q = Rotation.from_euler('ZYX', [0.7, 0.04, -0.02]).as_quat()
        roll, pitch = tp.imu_roll_pitch([q[3], q[0], q[1], q[2]])
        self.assertAlmostEqual(roll, -0.02, places=9)
        self.assertAlmostEqual(pitch, 0.04, places=9)


class TestSegmentTrack(unittest.TestCase):
    N = 43
    kp = np.full(43, 10.)
    kd = np.full(43, .1)
    limit = np.full(43, 1.4)
    order = np.arange(43)

    def _segs(self, name, n_ticks, angle=0., arm_lag=0.):
        seconds = n_ticks * tp.DT
        angles = np.zeros((4, self.N)); angles[:] = angle
        angles[:, tp.ARM] += arm_lag
        ff = np.zeros((4, self.N))
        return (name, seconds, angles, ff)

    def test_completes_and_reports_names(self):
        tr = tp.SegmentTrack([self._segs('lower', 5), self._segs('release', 5)], self.kp, self.kd, self.limit)
        for _ in range(12):
            tr.step(np.zeros(self.N), np.zeros(self.N), self.order)
        self.assertTrue(tr.done)
        self.assertEqual(tr.names, ['lower', 'release'])
        self.assertIsNone(tr.stall)

    def test_stall_aborts_after_sustained_arm_lag(self):
        # The plan moves the right arm by 0.5 rad over 1 s while the sensed arm stays put: the lag grows past the
        # baseline and sustains, so the detector trips well before the segment ends.
        angles = np.zeros((2, self.N)); angles[1, tp.ARM] = 0.5
        seg = ('insert', 1.0, angles, np.zeros((2, self.N)))
        tr = tp.SegmentTrack([seg], self.kp, self.kd, self.limit, stall_thresh=0.02, stall_ticks=20)
        ticks = 0
        for _ in range(1000):
            tr.step(np.zeros(self.N), np.zeros(self.N), self.order)
            ticks += 1
            if tr.done:
                break
        self.assertTrue(tr.done)
        self.assertIsNotNone(tr.stall)
        self.assertEqual(tr.stall['segment'], 'insert')
        self.assertLess(ticks, 1000)

    def test_no_stall_when_lag_stays_at_baseline(self):
        segs = self._segs('insert', 120, arm_lag=0.1)     # constant lag: it is the baseline, not a stall
        tr = tp.SegmentTrack([segs], self.kp, self.kd, self.limit, stall_thresh=0.02, stall_ticks=20)
        for _ in range(120):
            tr.step(np.zeros(self.N), np.zeros(self.N), self.order)
        self.assertIsNone(tr.stall)

    def test_leg_error_alone_does_not_stall(self):
        segs = self._segs('insert', 120)
        segs[2][:, 0] = 0.5                               # large leg error: legs are not driven by the plan
        tr = tp.SegmentTrack([segs], self.kp, self.kd, self.limit, stall_thresh=0.02, stall_ticks=20)
        for _ in range(120):
            tr.step(np.zeros(self.N), np.zeros(self.N), self.order)
        self.assertIsNone(tr.stall)

    def test_command_is_clipped_to_force_limit(self):
        segs = self._segs('lower', 50, angle=5.)
        tr = tp.SegmentTrack([segs], self.kp, self.kd, self.limit)
        cmd, _ = tr.step(np.zeros(self.N), np.zeros(self.N), self.order)
        self.assertTrue(np.all(np.abs(cmd) <= 1.4 + 1e-12))


class TestLeakGuard(unittest.TestCase):
    def test_placement_methods_read_no_truth_or_evaluator(self):
        methods = _carry_methods()
        self.assertEqual(set(methods), {'_rack_heading', '_place_begin', '_place_reason', '_place_law'})
        for name, src in methods.items():
            for word in FORBIDDEN:
                self.assertNotIn(word, src, name + ' mentions ' + word)

    def test_policy_module_imports_no_evaluator(self):
        tree = ast.parse((ROOT / 'transfer_place.py').read_text())
        mods = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom):
                mods.add(node.module or '')
            elif isinstance(node, ast.Import):
                mods.update(a.name for a in node.names)
        for bad in ('place_eval', 'insert_bench', 'carry_eval', 'engine', 'evaluation'):
            self.assertFalse(any(bad in m for m in mods), 'transfer_place imports ' + bad)

    def test_flag_default_off(self):
        src = (ROOT / 'carry.py').read_text()
        self.assertIn("TRANSFER_PLACE = os.environ.get('TRIM_TRANSFER_PLACE', '0') == '1'", src)


if __name__ == '__main__':
    unittest.main()
