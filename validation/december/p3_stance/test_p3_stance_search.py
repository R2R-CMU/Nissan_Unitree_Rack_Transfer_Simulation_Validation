"""Unit tests for the part3 stance search helpers (development; gate pending).
The model tests need the design tree (trimstack.job.ROOT); they skip without it. No workstation paths.
Run: python -B -m unittest validation/december/p3_stance/test_p3_stance_search.py
"""
import sys
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import p3_stance_search as P  # noqa: E402


class StanceQpos(unittest.TestCase):
    def test_shift_and_yaw(self):
        q = np.zeros(50)
        q[3] = 1.
        out = P.stance_qpos(q, -.1, .2, 30.)
        self.assertAlmostEqual(out[0], -.1)
        self.assertAlmostEqual(out[1], .2)
        yaw = Rot.from_quat(np.roll(out[3:7], -1)).as_euler('ZYX', degrees=True)[0]
        self.assertAlmostEqual(yaw, 30., places=6)
        self.assertTrue(np.array_equal(out[7:], q[7:]))


class _Slab:
    """Stand-in PartSDF: surface samples on the plane z = 0; 'inside' is z < 0 (a wall face)."""
    SIGN_M = .015

    def __init__(self):
        from scipy.spatial import cKDTree
        g = np.linspace(-.05, .05, 41)
        self.V = np.array([[x, y, 0.] for x in g for y in g])
        self.tree = cKDTree(self.V)
        self.lo, self.hi = np.array([-.1, -.1, -.1]), np.array([.1, .1, .1])

    def inside(self, p):
        return p[2] < 0


class SignedMin(unittest.TestCase):
    def test_signs_a_point_beyond_the_four_nearest(self):
        part = _Slab()
        outside = np.array([[0, 0, 1e-4], [0, 0, 2e-4], [0, 0, 3e-4], [0, 0, 4e-4]])
        pts = np.vstack([outside, [[0, 0, -8e-4]]])
        self.assertGreater(P.signed_min(part, pts, check=4), 0)     # the old behaviour: unsigned, passes
        self.assertLess(P.signed_min(part, pts), 0)                  # every point under SIGN_M is tested

    def test_far_and_out_of_box(self):
        part = _Slab()
        self.assertAlmostEqual(P.signed_min(part, np.array([[0, 0, .05]])), .05)
        self.assertEqual(P.signed_min(part, np.array([[1., 0, 0]])), np.inf)


def _root():
    try:
        from trimstack.job import ROOT
    except Exception:
        return None
    return ROOT if (Path(ROOT) / 'approach.xml').exists() else None


@unittest.skipUnless(_root(), 'needs the design tree')
class Model(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import trimstack.motion as M
        cls.M = M
        cls.root = _root()
        cls.arm = M._Arm(cls.root)

    def test_design_heights_keep_slot_base(self):
        for slot in ('S25', 'S28'):
            for z in (0.6719, 0.6217):
                q, extrap = P.stance_at_height(self.root, slot, z)
                self.assertFalse(extrap)
                self.assertAlmostEqual(q[2], z, places=3)
                self.assertTrue(np.allclose(q[:2], self.M.dock_qpos(self.root, slot)[:2]))

    def test_solve10_reaches_own_fk_and_respects_waist_limits(self):
        q = self.M.dock_qpos(self.root, 'S25')
        t = q.copy()
        t[36:43] += np.array([.2, -.1, .1, .2, .1, -.1, .1])
        t[19:22] = [.3, .2, .3]
        d = self.arm.d
        d.qpos[:] = t
        import mujoco as mj
        mj.mj_kinematics(self.arm.m, d)
        p, R = d.xpos[self.arm.hand].copy(), d.xmat[self.arm.hand].reshape(3, 3).copy()
        sol = P.solve10(self.arm, q, p, R)
        d.qpos[:] = sol
        mj.mj_kinematics(self.arm.m, d)
        self.assertLess(np.linalg.norm(d.xpos[self.arm.hand] - p), 1e-3)
        lo, hi = P.limits(self.arm.m, P.WAIST_Q, P.WAIST_MARGIN_RAD)
        self.assertTrue(np.all(sol[19:22] >= lo - 1e-9) and np.all(sol[19:22] <= hi + 1e-9))

    def test_reach_radius_bounds_samples(self):
        import mujoco as mj
        q = self.M.dock_qpos(self.root, 'S25')
        r = P.reach_radius(self.arm, q, n=300)
        lo, hi = self.arm.ranges
        rng = np.random.default_rng(1)
        sh = self.arm.m.body('right_shoulder_pitch_link').id
        d = self.arm.d
        for a in lo + (hi - lo) * rng.uniform(size=(300, 7)):
            d.qpos[:] = q
            d.qpos[36:43] = a
            mj.mj_kinematics(self.arm.m, d)
            self.assertLessEqual(np.linalg.norm(d.xpos[self.arm.hand] - d.xpos[sh]), r + 1e-6)


if __name__ == '__main__':
    unittest.main()
