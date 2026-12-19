"""Physics-free checks that the DEVELOPMENT stall detector is off by default. Run: python -m unittest trimstack.test_stall_detector

No simulation is stepped. Development label: gate pending."""
import inspect
import unittest

from trimstack import insert_bench


class StallDetectorDefaultOff(unittest.TestCase):
    def test_run_default_has_no_stall(self):
        sig = inspect.signature(insert_bench.Bench.run)
        self.assertIsNone(sig.parameters['stall'].default)

    def test_run_variant_default_off(self):
        sig = inspect.signature(insert_bench.run_variant)
        self.assertIs(sig.parameters['stall_detect'].default, False)
        self.assertFalse(sig.parameters['log_rack'].default)

    def test_thresholds_are_proprioceptive_constants(self):
        self.assertAlmostEqual(insert_bench.STALL_LEG_RAD, 0.008)
        self.assertEqual(insert_bench.STALL_TICKS, 20)


if __name__ == '__main__':
    unittest.main()
