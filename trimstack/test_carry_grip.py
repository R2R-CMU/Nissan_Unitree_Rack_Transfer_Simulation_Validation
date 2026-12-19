"""Unit tests for the effort-maintaining grip (TRIM_CARRY_GRIP_EFFORT, development only).

Run: python -m unittest trimstack.test_carry_grip -v
"""
import ast
import pathlib
import unittest

import numpy as np

from trimstack import grip

ROOT = pathlib.Path(__file__).resolve().parent
FORBIDDEN = ('tactile', 'contact', 'qpos', 'truth', 'trajectory', 'geom', 'sensor', 'part_')


def _cmd(kp, tgt, sensed, ff=0., qd=0., kd=0.12):
    return ff + kp*(tgt - sensed) - kd*qd


class TestHoldEffort(unittest.TestCase):
    def test_hold_effort_is_hold_law_clipped(self):
        tau = grip.hold_effort(np.array([0.01]), np.array([10.]), np.array([0.283]), np.array([0.237]),
                               np.array([0.]), np.array([0.12]), np.array([1.4]))
        self.assertAlmostEqual(float(tau[0]), 0.01 + 10*0.046, places=9)
        big = grip.hold_effort(np.array([0.]), np.array([10.]), np.array([1.]), np.array([0.]),
                               np.array([0.]), np.array([0.12]), np.array([1.4]))
        self.assertEqual(float(big[0]), 1.4)


class TestGripTarget(unittest.TestCase):
    kp = np.array([10.])
    lo = np.array([-1.]); hi = np.array([1.5])

    def test_first_tick_equals_baseline_command(self):
        # At the hold instant the effort target coincides with the hold target, so the command is the baseline command.
        sensed = np.array([0.237]); hold = np.array([0.283]); qd = np.array([0.])
        tau = grip.hold_effort(np.zeros(1), self.kp, hold, sensed, qd, np.array([.12]), np.array([1.4]))
        cap = np.array([1.4])
        tgt = grip.initial_target(tau, self.kp, sensed, hold, self.lo, self.hi, cap)
        self.assertAlmostEqual(float(tgt[0]), 0.283, places=9)
        self.assertAlmostEqual(float(_cmd(10., tgt[0], sensed[0], qd=qd[0])), float(tau[0]), places=9)

    def test_effort_held_after_finger_passes_hold_target(self):
        # The part shifts: the finger moves past the fixed hold target. The baseline command would reverse (opening);
        # the effort target keeps the closing effort at tau.
        tau = np.array([0.46]); cap = np.array([1.4]); hold = np.array([0.283])
        prev = np.array([0.283])
        sensed = np.array([0.300])
        tgt, hit = grip.grip_target(tau, self.kp, sensed, hold, prev, self.lo, self.hi, cap, np.inf)
        self.assertAlmostEqual(float(_cmd(10., tgt[0], sensed[0])), 0.46, places=9)
        self.assertFalse(bool(hit[0]))
        base = float(_cmd(10., hold[0], sensed[0]))
        self.assertLess(base, 0.)   # baseline reverses here

    def test_rate_limit(self):
        tau = np.array([0.46]); cap = np.array([1.4])
        tgt, _ = grip.grip_target(tau, self.kp, np.array([0.5]), np.array([0.283]), np.array([0.283]),
                                  self.lo, self.hi, cap, 0.002)
        self.assertAlmostEqual(float(tgt[0]), 0.283 + 0.002, places=9)

    def test_overdrive_cap_and_flag(self):
        # tau above the force limit is capped by the offset cap/kp; the flag marks the cap-hit tick.
        tau = np.array([1.4]); cap = np.array([0.7])     # cap offset 0.07 rad at kp 10
        tgt, hit = grip.grip_target(tau, self.kp, np.array([0.2]), np.array([0.2]), np.array([0.2]),
                                    self.lo, self.hi, cap, np.inf)
        self.assertAlmostEqual(float(tgt[0]), 0.27, places=9)
        self.assertTrue(bool(hit[0]))

    def test_zero_effort_joint_keeps_hold_target(self):
        tau = np.array([0.0]); cap = np.array([1.4])
        tgt, hit = grip.grip_target(tau, self.kp, np.array([0.1]), np.array([0.283]), np.array([0.283]),
                                    self.lo, self.hi, cap, np.inf)
        self.assertEqual(float(tgt[0]), 0.283)
        self.assertFalse(bool(hit[0]))

    def test_joint_range_clamp(self):
        tau = np.array([5.0]); cap = np.array([5.0])
        tgt, _ = grip.grip_target(tau, self.kp, np.array([1.4]), np.array([1.4]), np.array([1.4]),
                                  self.lo, self.hi, cap, np.inf)
        self.assertLessEqual(float(tgt[0]), 1.5)

    def test_floor_mode_never_below_effort(self):
        # Finger well short of the hold target with a small effort: the floor takes the hold target (more closed),
        # so the effort is at least the hold effort, and at least tau.
        tau = np.array([0.1]); cap = np.array([1.4])
        sensed = np.array([0.2]); hold = np.array([0.283])
        tgt, _ = grip.grip_target(tau, self.kp, sensed, hold, hold.copy(), self.lo, self.hi, cap, np.inf, mode='floor')
        self.assertAlmostEqual(float(tgt[0]), 0.283, places=9)
        self.assertGreaterEqual(float(_cmd(10., tgt[0], sensed[0])), 0.1 - 1e-12)

    def test_literal_and_floor_differ_short_of_hold(self):
        # Finger short of the hold target: literal places the target at sensed + tau/kp (short of hold, so the effort
        # is below the hold effort); floor takes the hold target (the more closed one).
        tau = np.array([0.1]); cap = np.array([1.4])
        sensed = np.array([0.2]); hold = np.array([0.283])
        a, _ = grip.grip_target(tau, self.kp, sensed, hold, hold.copy(), self.lo, self.hi, cap, np.inf, 'literal')
        b, _ = grip.grip_target(tau, self.kp, sensed, hold, hold.copy(), self.lo, self.hi, cap, np.inf, 'floor')
        self.assertAlmostEqual(float(a[0]), 0.21, places=9)
        self.assertAlmostEqual(float(b[0]), 0.283, places=9)

    def test_literal_first_tick_equals_hold_effort(self):
        # With a feedforward term the literal first tick still commands exactly the hold effort.
        ff = np.array([-0.1]); sensed = np.array([0.237]); hold = np.array([0.283]); cap = np.array([1.4])
        tau = grip.hold_effort(ff, self.kp, hold, sensed, np.zeros(1), np.array([.12]), np.array([1.4]))
        tgt = grip.initial_target(tau, self.kp, sensed, hold, self.lo, self.hi, cap, 'literal')
        self.assertAlmostEqual(float(self.kp[0]*(tgt[0]-sensed[0])), float(tau[0]), places=9)

    def test_literal_and_floor_agree_past_hold(self):
        tau = np.array([0.46]); cap = np.array([1.4])
        sensed = np.array([0.300]); hold = np.array([0.283])
        a, _ = grip.grip_target(tau, self.kp, sensed, hold, hold.copy(), self.lo, self.hi, cap, np.inf, 'literal')
        b, _ = grip.grip_target(tau, self.kp, sensed, hold, hold.copy(), self.lo, self.hi, cap, np.inf, 'floor')
        self.assertAlmostEqual(float(a[0]), float(b[0]), places=9)

    def test_bad_mode_rejected(self):
        with self.assertRaises(ValueError):
            grip.grip_target(np.array([0.1]), self.kp, np.array([0.]), np.array([0.]), np.array([0.]),
                             self.lo, self.hi, np.array([1.]), np.inf, mode='squeeze')

    def test_vector_independence(self):
        # Each joint is computed on its own: a zero-effort joint in the same vector does not change the closing joint.
        tau = np.array([0.46, 0.0]); cap = np.array([1.4, 1.4])
        sensed = np.array([0.300, 0.1]); hold = np.array([0.283, 0.2]); prev = hold.copy()
        lo = np.array([-1., -1.]); hi = np.array([1.5, 1.5])
        tgt, _ = grip.grip_target(tau, np.array([10., 10.]), sensed, hold, prev, lo, hi, cap, np.inf)
        self.assertAlmostEqual(float(tgt[0]), 0.346, places=9)
        self.assertEqual(float(tgt[1]), 0.2)


class TestLeakGuard(unittest.TestCase):
    """The grip path may read only joints, rates and its stored hold law (no tactile, contacts or truth)."""

    def _functions(self):
        tree = ast.parse((ROOT / 'carry.py').read_text())
        out = {}
        for node in ast.walk(tree):
            if isinstance(node, ast.ClassDef) and node.name == 'Carry':
                for f in node.body:
                    if isinstance(f, ast.FunctionDef) and f.name in ('_grip_start', '_grip_apply'):
                        out[f.name] = ast.get_source_segment((ROOT / 'carry.py').read_text(), f).lower()
        return out

    def test_carry_grip_methods_have_no_forbidden_inputs(self):
        fns = self._functions()
        self.assertEqual(set(fns), {'_grip_start', '_grip_apply'})
        for name, src in fns.items():
            for word in FORBIDDEN:
                self.assertNotIn(word, src, name + ' mentions ' + word)

    def test_pure_module_has_no_forbidden_inputs(self):
        body = (ROOT / 'grip.py').read_text().lower().split('"""', 2)[-1]   # code after the module docstring
        for word in FORBIDDEN:
            self.assertNotIn(word, body, 'grip.py mentions ' + word)


if __name__ == '__main__':
    unittest.main()
