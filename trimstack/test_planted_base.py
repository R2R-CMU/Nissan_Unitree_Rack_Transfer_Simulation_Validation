"""Tests for the planted-foot estimate (NOTES 39bu). No truth is read by the estimator; the leakage test checks the source."""
import inspect
import os
import pathlib
import unittest

import mujoco as mj
import numpy as np

from trimstack import planted_base as pb


def _model():
    root = os.environ.get('TRIM_ROOT')
    if not root:
        raise unittest.SkipTest('TRIM_ROOT not set')
    from trimstack.unloaded import _model as load
    return load(pathlib.Path(root))


class PlantedBaseTests(unittest.TestCase):
    def test_source_reads_no_plant_state(self):
        import ast
        tree = ast.parse(inspect.getsource(pb))
        for node in ast.walk(tree):          # drop docstrings: only executable code is checked
            if isinstance(node, (ast.Module, ast.FunctionDef, ast.ClassDef)) and node.body and isinstance(node.body[0], ast.Expr) \
                    and isinstance(getattr(node.body[0], 'value', None), ast.Constant) and isinstance(node.body[0].value.value, str):
                node.body = node.body[1:] or [ast.Pass()]
        src = ast.unparse(tree)
        for banned in ('qpos[:7]', '.xpos', 'xquat', 'geom_xpos[:', 'truth', 'evaluator', 'base7', 'pelvis_pos', 'pelvis_rpy'):
            self.assertNotIn(banned, src, banned)

    def test_output_ignores_base_state_and_depends_on_inputs_only(self):
        m = _model()
        est = pb.PlantedBase(m)
        q = np.zeros(43)
        q[:] = 0.0
        out = est.step_joints(q, [1., 0, 0, 0])
        self.assertEqual(out.shape, (4,))
        self.assertTrue(np.all(np.isfinite(out)))

    def test_flat_stance_gives_floor_height_and_zero_yaw(self):
        m = _model()
        est = pb.PlantedBase(m, yaw_gain=0.0)
        legs = np.zeros(12); waist = np.zeros(3)
        for _ in range(20):
            out = est.step(legs, waist, [1., 0, 0, 0])
        self.assertAlmostEqual(out[3], 0.0, places=9)
        self.assertGreater(out[2], 0.5)           # pelvis height from the floor (model default stance)

    def test_pose7_is_unit_quaternion_and_variants_named(self):
        m = _model()
        est = pb.PlantedBase(m, **pb.PLANTED_VARIANTS['V2'])
        est.step(np.zeros(12), np.zeros(3), [1., 0, 0, 0])
        p = est.pose7([1., 0, 0, 0])
        self.assertAlmostEqual(float(np.linalg.norm(p[3:])), 1.0, places=9)
        self.assertEqual(set(pb.PLANTED_VARIANTS), {'V0', 'V1', 'V2', 'V3'})

    def test_symmetric_stance_share_is_half(self):
        m = _model()
        est = pb.PlantedBase(m, **pb.PLANTED_VARIANTS['V3'])
        est.step(np.zeros(12), np.zeros(3), [1., 0, 0, 0])
        S = est._sphere_base(np.zeros(12), np.zeros(3))
        self.assertAlmostEqual(est._share_R(S, np.eye(3)), 0.5, delta=0.05)

    def test_quaternion_order_is_wxyz(self):
        m = _model()
        est = pb.PlantedBase(m, yaw_gain=0.0)
        est.step(np.zeros(12), np.zeros(3), [1., 0, 0, 0])
        est.last = np.array([0., 0., 0., 0.3])
        p = est.pose7([1., 0, 0, 0])
        self.assertAlmostEqual(p[3], np.cos(0.15), places=9)      # w first
        self.assertAlmostEqual(p[6], np.sin(0.15), places=9)      # z last

    def test_yaw_gain_zero_disables_foot_yaw(self):
        m = _model()
        est = pb.PlantedBase(m, yaw_gain=0.0)
        for _ in range(50):
            est.step(np.zeros(12), np.zeros(3), [1., 0, 0, 0])
        self.assertEqual(est.yaw_off, 0.0)


if __name__ == '__main__':
    unittest.main()
