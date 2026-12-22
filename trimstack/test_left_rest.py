import unittest

import numpy as np

from trimstack import left_rest as LR


class LeftRest(unittest.TestCase):
    def test_default_off_returns_input_object(self):
        v = [0.0] * 43
        self.assertIs(LR.apply_left_rest(v), v)

    def test_on_changes_only_the_left_shoulder_roll_and_returns_array(self):
        v = np.arange(43, dtype=float) * 0.01
        out = LR.apply_left_rest(v, enabled=True, target_roll=0.40)
        self.assertIsInstance(out, np.ndarray)
        self.assertEqual(out[LR.LEFT_ROLL_K], 0.40)
        self.assertEqual(list(np.flatnonzero(out != v)), [LR.LEFT_ROLL_K])
        self.assertAlmostEqual(v[LR.LEFT_ROLL_K], 0.16)     # input not modified

    def test_roll_index_matches_left_arm_order(self):
        from trimstack import insert_bench as IB
        self.assertEqual(IB.LEFT_ARM_NAMES[LR.LEFT_ROLL_K - 15], LR.LEFT_ROLL_JOINT)

    def test_range_checks_inclusive(self):
        for bad in (0.29, 0.51, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                LR.checked_roll(bad)
        self.assertEqual(LR.checked_roll(0.30), 0.30)
        self.assertEqual(LR.checked_roll(0.50), 0.50)

    def test_default_value(self):
        self.assertEqual(LR.DEFAULT_ROLL_RAD, 0.35)

    def test_offset_from_start_roll_and_composer_limit(self):
        self.assertAlmostEqual(LR.roll_offset(0.12, 0.35), 0.23)
        self.assertAlmostEqual(LR.roll_offset(0.12, 0.42), 0.30)
        for target in (0.45, 0.50):                 # offsets 0.33 and 0.38 exceed the composer limit
            with self.assertRaises(ValueError):
                LR.roll_offset(0.12, target)
        with self.assertRaises(ValueError):
            LR.roll_offset(float('nan'), 0.35)

    def test_wrong_shape_refused_when_on(self):
        with self.assertRaises(ValueError):
            LR.apply_left_rest([0.0] * 42, enabled=True)


if __name__ == '__main__':
    unittest.main()
