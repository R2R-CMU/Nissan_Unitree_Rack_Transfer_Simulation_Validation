"""Physics-free checks of the leg odometry stance rule (TRIM_LEG_ODOMETRY). Run from the repository root:
python -m unittest trimstack.test_leg_odometry

No simulation is stepped. The fake skill gives ankle positions in the odometry frame from a known pelvis path, with both
feet fixed in the world, so the correct pelvis position is known and the test does not use any simulator state."""
import os
import unittest
from unittest import mock
from types import SimpleNamespace

import numpy as np

from trimstack import leg_odometry
from trimstack.locomotion import LocoSkill

W = np.array([[0.00, 0.00], [0.20, 0.00]])          # world ankle positions (both planted)


def pelvis(t):
    return np.array([-0.50 - 0.01 * t, 0.0])          # pelvis moves 1 cm per block


class FakeSkill:
    """Only what the odometry touches: _feet_relative, p, anchor, stance, height and data.qpos."""

    def __init__(self, z_of):
        self.z_of = z_of                              # joints -> ankle heights (2,)
        self.p = np.zeros(2)
        self.anchor = None
        self.stance = None
        self.height = 0.
        self.data = SimpleNamespace(qpos=np.zeros(50))

    def _feet_relative(self, joints):
        t = int(joints)
        feet = np.zeros((2, 3))
        feet[:, :2] = W - pelvis(t)                   # ankle position relative to the pelvis (odometry frame)
        feet[:, 2] = self.z_of(t)
        return feet, 0.765


def run(step, z_of, n=40):
    sk = FakeSkill(z_of)
    sk.p = pelvis(0).copy()
    err = []
    for t in range(n):
        step(sk, t)
        err.append(float(np.max(np.abs(sk.p - pelvis(t)))))
    return sk, np.array(err)


def new(sk, t):
    leg_odometry.update(sk, t)


def legacy(sk, t):
    LocoSkill._odometry(sk, t)


class LegOdometryRule(unittest.TestCase):
    def test_flag_default_off(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop(leg_odometry.ENV, None)
            self.assertFalse(leg_odometry.enabled())
            os.environ[leg_odometry.ENV] = '1'
            self.assertTrue(leg_odometry.enabled())

    def test_planted_pair_tracks_pelvis_exactly(self):
        _, err = run(new, lambda t: np.array([0.034, 0.034]))
        self.assertLess(err.max(), 1e-9)

    def test_switch_keeps_block_motion(self):
        # The lower foot changes at block 20 (both feet still planted). The new rule keeps the pelvis path exactly;
        # the baseline drops one block of motion (1 cm here) at the switch.
        z = lambda t: np.array([0.034, 0.043]) if t < 20 else np.array([0.034, 0.014])
        sk_new, err_new = run(new, z)
        self.assertLess(err_new.max(), 1e-9)
        self.assertEqual(sk_new.stance, 1)
        _, err_old = run(legacy, z)
        self.assertGreater(err_old.max(), 5e-3)

    def test_lowest_ankle_selected_at_nine_mm_difference(self):
        # The baseline needs a 1 cm margin to switch; a 9 mm difference (the swing height in the walk data) never
        # switches, so the anchor stays on the foot that moves. The lowest-ankle rule selects the lower foot.
        z = lambda t: np.array([0.034, 0.043]) if t < 5 else np.array([0.043, 0.034])   # foot 1 becomes 9 mm lower
        sk_new, _ = run(new, z)
        self.assertEqual(sk_new.stance, 1)
        sk_old, _ = run(legacy, z)
        self.assertEqual(sk_old.stance, 0)

    def test_reanchor_with_stance_kept(self):
        # The walk code sets p and anchor = None mid-run (visual re-anchor) and keeps stance. Must not raise and must
        # re-anchor on the current stance foot with the new p.
        sk, _ = run(new, lambda t: np.array([0.034, 0.043]), n=10)
        sk.p = pelvis(10) + np.array([0.01, 0.0])
        sk.anchor = None
        for t in range(10, 20):
            leg_odometry.update(sk, t)
        self.assertLess(np.max(np.abs(sk.p - (pelvis(19) + np.array([0.01, 0.0])))), 1e-9)

    def test_no_truth_in_estimator(self):
        with open(leg_odometry.__file__) as f:
            src = f.read()
        for word in ('trajectory', 'truth', 'tick_truth', 'qpos_true', 'phase_truth'):
            self.assertNotIn(word, src)


if __name__ == '__main__':
    unittest.main()
