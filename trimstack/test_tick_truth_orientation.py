"""Tick truth (evaluation only): base quaternion columns 7:11 are written, and no policy module reads tick_truth."""
import pathlib
import unittest

ROOT = pathlib.Path(__file__).resolve().parent
POLICY_FILES = ('navigation.py', 'carry.py', 'policy.py', 'locomotion.py', 'transfer_place.py', 'insert_plan.py',
                'carry_plan.py', 'sensor_contract.py', 'place_base_gate.py', 'motion.py')


class TickTruthOrientationTests(unittest.TestCase):
    def test_engine_writes_quaternion_after_existing_columns(self):
        src = (ROOT / 'engine.py').read_text()
        self.assertIn('d.qpos[3],d.qpos[4],d.qpos[5],d.qpos[6]', src)

    def test_policy_modules_do_not_read_tick_truth(self):
        for name in POLICY_FILES:
            text = (ROOT / name).read_text()
            self.assertNotIn('tick_truth', text, name)
            self.assertNotIn('tick_truth.npz', text, name)


if __name__ == '__main__':
    unittest.main()
