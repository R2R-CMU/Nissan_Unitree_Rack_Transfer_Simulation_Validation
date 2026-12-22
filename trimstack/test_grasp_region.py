"""Default-off sampling window (`region`) in the library sampler (development; simulation only).

Run: python -m unittest trimstack.test_grasp_region
The default path must give the same candidates as the explicit default bounds, for both the aligned and the
non-aligned sampling modes. Uses the workcell root and the part2 CAD, as test_grasp_window does.
"""
import unittest

from . import grasps as L
from .grasp_bench import Bench
from .job import ROOT


class TestRegionDefault(unittest.TestCase):
    def setUp(self):
        self.b = Bench(ROOT, 'part2', spec={'source_slot': 'S07', 'setback_m': 0.006 - 0.36})

    def test_default_equals_explicit_default_bounds(self):
        for mode, bounds in (('aligned', (0.006, 0.045)), ('tucked', (0.004, 0.063))):
            with self.subTest(mode=mode):
                c0, r0 = L._sample(self.b, 37, 300, mode)
                c1, r1 = L._sample(self.b, 37, 300, mode, bounds)
                self.assertEqual([c['id'] for c in c0], [c['id'] for c in c1])
                self.assertEqual(dict(r0), dict(r1))
                for a, b2 in zip(c0, c1):
                    self.assertEqual(a['T_part_hand'], b2['T_part_hand'])


if __name__ == '__main__':
    unittest.main()


class TestGenerateRegionPassThrough(unittest.TestCase):
    def test_generate_signature_defaults_to_no_region(self):
        import inspect
        self.assertIsNone(inspect.signature(L.generate).parameters['region'].default)
