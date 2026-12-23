"""Start-time rules of the insert continuation (carry.insert_timing_rules), from the environment only. No simulation."""
import unittest

from . import carry as C


def rules(**env):
    return C.insert_timing_rules(env, constant=env.get('TRIM_INSERT_ARM_PATH') == 'constant')


class TimingRules(unittest.TestCase):
    def test_rest_mode_default_8_s_no_arm(self):
        r = rules(TRIM_INSERT_ARM_PATH='constant', TRIM_RUN_B='rest')
        self.assertEqual(r['hold_s'], 8.0); self.assertGreater(r['arm_t'], r['hold_s'])

    def test_rest_mode_ignores_the_constant_path_length_rule(self):
        r = rules(TRIM_RUN_B='rest', TRIM_RUN_B_REST_S='6', TRIM_INSERT_ARM_PATH='constant', TRIM_INSERT_HOLD_S='6', TRIM_INSERT_ARM_T='100')
        self.assertEqual(r['hold_s'], 6.0)

    def test_rest_mode_bounds_are_6_to_20(self):
        for bad in ('5.9', '20.1'):
            with self.assertRaises(ValueError):
                rules(TRIM_INSERT_ARM_PATH='constant', TRIM_RUN_B='rest', TRIM_RUN_B_REST_S=bad)
        self.assertEqual(rules(TRIM_INSERT_ARM_PATH='constant', TRIM_RUN_B='rest', TRIM_RUN_B_REST_S='20')['hold_s'], 20.0)

    def test_rest_mode_refuses_a_stored_path(self):
        with self.assertRaisesRegex(ValueError, 'needs TRIM_INSERT_ARM_PATH=constant'):
            rules(TRIM_RUN_B='rest', TRIM_INSERT_ARM_PATH='lead.npz')

    def test_other_modes_constant_path_needs_arm_start_plus_3_5(self):
        with self.assertRaisesRegex(ValueError, 'TRIM_INSERT_HOLD_S must be at least 103.5'):
            rules(TRIM_INSERT_ARM_PATH='constant', TRIM_INSERT_ARM_T='100', TRIM_INSERT_HOLD_S='6')     # the 11 s refusal of trial 1
        self.assertEqual(rules(TRIM_INSERT_ARM_PATH='constant', TRIM_INSERT_ARM_T='100', TRIM_INSERT_HOLD_S='103.5')['hold_s'], 103.5)

    def test_other_modes_stored_path_rule_unchanged(self):
        with self.assertRaisesRegex(ValueError, 'must be at least 65.0'):
            rules(TRIM_INSERT_ARM_PATH='lead.npz', TRIM_INSERT_HOLD_S='10')
        self.assertEqual(rules(TRIM_INSERT_ARM_PATH='lead.npz', TRIM_INSERT_HOLD_S='65')['arm_t'], 2.0)


if __name__ == '__main__':
    unittest.main()
