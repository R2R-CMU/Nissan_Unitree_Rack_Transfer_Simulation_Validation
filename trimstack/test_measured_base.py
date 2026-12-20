"""Measured planner base (DEVELOPMENT, flag TRIM_PLACE_MEASURED_BASE, default off).

Leak test (always runs): the measured base may read only the IMU attitude, the leg encoders, the destination fit and
nominal design data. It must not reference any simulator-truth name.
Numeric checks need TRIM_ROOT (design root) and TRIM_HOLD_RUN (a recorded hold); they skip with the reason otherwise.
Run: python -m unittest trimstack.test_measured_base
"""
import ast
import os
import pathlib
import unittest

import numpy as np

from trimstack import transfer_place as tp

SRC = pathlib.Path(tp.__file__).read_text()
TRUTH_NAMES = {'final_qpos', 'T_truth', 'truth', 'part_adr', 'qpos_truth', 'bench', 'sim', 'trajectory', 'hold_frames'}


def _names(func_name):
    tree = ast.parse(SRC)
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == func_name:
            return {n.id for n in ast.walk(node) if isinstance(n, ast.Name)} | \
                   {n.attr for n in ast.walk(node) if isinstance(n, ast.Attribute)}
    raise AssertionError('no function ' + func_name)


class LeakTest(unittest.TestCase):
    def test_measured_base_reads_no_truth(self):
        for fn in ('measured_base_estimate', '_min_foot_z'):
            names = _names(fn)
            self.assertFalse(names & TRUTH_NAMES, fn + ' references a truth name: ' + str(names & TRUTH_NAMES))

    def test_measured_base_signature_is_sensor_only(self):
        import inspect
        params = list(inspect.signature(tp.measured_base_estimate).parameters)
        self.assertEqual(params, ['root', 'imu_wxyz', 'joints', 'b', 'lateral_y', 'heading_rad'])

    def test_flag_default_off(self):
        if 'TRIM_PLACE_MEASURED_BASE' not in os.environ:
            self.assertFalse(tp.MEASURED_BASE)

    def test_carry_uses_flag_branch(self):
        src = pathlib.Path(tp.__file__).with_name('carry.py').read_text()
        self.assertIn('if tplace.MEASURED_BASE:', src)
        self.assertIn('tplace.measured_base_estimate(self.root, self.imu, obs.joints', src)


class NumericChecks(unittest.TestCase):
    def setUp(self):
        self.root = os.environ.get('TRIM_ROOT')
        self.hold = os.environ.get('TRIM_HOLD_RUN')
        if not self.root:
            self.skipTest('needs TRIM_ROOT (design root)')
        if not self.hold or not (pathlib.Path(self.hold) / 'trajectory.npz').exists():
            self.skipTest('needs TRIM_HOLD_RUN with trajectory.npz (recorded nominal dock posture)')
        z = np.load(pathlib.Path(self.hold) / 'trajectory.npz', allow_pickle=True)
        self.joints = np.asarray(z['final_qpos'], float)[7:50]

    def test_nominal_posture_maps_to_planner_base_height(self):
        z = tp.measured_base_estimate(self.root, [1., 0., 0., 0.], self.joints, 0.5, 0., 0.)[2]
        self.assertLess(abs(z - tp.PLACE_BASE_Z), 0.0005)

    def test_tilt_changes_height_in_expected_direction(self):
        pitch_up = tp.measured_base_estimate(self.root, _wxyz(0., 5.), self.joints, 0.5, 0., 0.)[2]
        level = tp.measured_base_estimate(self.root, [1., 0., 0., 0.], self.joints, 0.5, 0., 0.)[2]
        self.assertGreater(pitch_up - level, 0.003)
        self.assertLess(pitch_up - level, 0.020)


def _wxyz(roll_deg, pitch_deg):
    from scipy.spatial.transform import Rotation
    q = Rotation.from_euler('ZYX', [0., np.radians(pitch_deg), np.radians(roll_deg)]).as_quat()
    return [q[3], q[0], q[1], q[2]]



def _imu(pitch_deg, roll_deg):
    return _wxyz(roll_deg, pitch_deg)


class LevelGateTest(unittest.TestCase):
    def _run(self, fn, dt=0.02, t_end=12.0):
        g = tp.LevelGate(0.0)
        t = 0.0
        out = ('wait', None)
        while t <= t_end:
            out = g.update(t, _imu(*fn(t)))
            if out[0] != 'wait':
                return t, out
            t += dt
        return t, out

    def test_settled_in_band_is_ready(self):
        t, (st, _) = self._run(lambda t: (-1.9, 1.1))
        self.assertEqual(st, 'ready')
        self.assertLess(t, 2.5)

    def test_out_of_band_times_out_with_reason(self):
        t, (st, why) = self._run(lambda t: (3.0, 1.0))
        self.assertEqual(st, 'timeout')
        self.assertIn('not settled', why)

    def test_oscillating_never_ready(self):
        t, (st, why) = self._run(lambda t: (-1.5 + 1.2 * np.sin(4 * t), 0.5))
        self.assertEqual(st, 'timeout')

    def test_settles_late_is_ready_after_settling(self):
        def fn(t):
            return (-1.5 + (1.5 * np.sin(4 * t) if t < 3.0 else 0.0), 1.0)
        t, (st, _) = self._run(fn)
        self.assertEqual(st, 'ready')
        self.assertGreater(t, 3.0)


if __name__ == '__main__':
    unittest.main()
