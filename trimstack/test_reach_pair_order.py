"""Unit tests for the reach-map pair order (trimstack/reach_pair_order.py). Development; gate pending."""
import os
import unittest

import numpy as np

from . import reach_pair_order as rpo
from . import transfer_place as tp

# MATCHED rows: (estimate range m, estimate lateral m, realised range mm, realised lateral mm) of three matched runs in
# reach_map_d01_part1_20261220.json: base-s9311-r1, base-s9312-r1, base-s9314-r1.
MATCHED = [
    (0.5016, 0.0764, 8.4, 4.4),
    (0.4813, 0.0955, 27.9, 23.5),
    (0.5136, 0.0818, -3.6, 9.9),
]


class Conversion(unittest.TestCase):
    def test_range_and_lateral_match_realised_ends(self):
        for rng, lat, r_real, l_real in MATCHED:
            base = tp.base_estimate(rng, lat, 0.)
            cell_r, cell_l, _ = rpo.base_to_cell(base)
            self.assertLess(abs(cell_r - r_real), 2.0, (rng, cell_r, r_real))
            self.assertLess(abs(cell_l - l_real), 2.0, (lat, cell_l, l_real))

    def test_nominal_constants_are_the_fitted_medians(self):
        self.assertEqual(rpo.RANGE_SUM_MM, 510.0)
        self.assertEqual(rpo.LATERAL_DIFF_MM, 72.0)


class Lookup(unittest.TestCase):
    def test_seed_9312_point_and_recorded_pairs(self):
        base = tp.base_estimate(0.4813, 0.0955, 0.1155)
        self.assertEqual(rpo.nearest_range_lateral(base), (50, 25))
        rec = rpo.recorded_pairs(base)
        self.assertTrue(rec)
        # the map recorded only the configured pair at (+50, +25) mm; it is not the map pair (0.85, 0.47, 0.2)
        self.assertTrue(all(te == (0.85, 0.3, 0.4) for _, te in rec))

    def test_order_puts_recorded_pairs_first_and_is_stable(self):
        base = tp.base_estimate(0.4813, 0.0955, 0.1155)
        far = (np.array([-0.2, 0., 0.]), np.array([0.85, 0.47, 0.2]))
        near = (np.array([-0.2, 0., 0.]), np.array([0.85, 0.3, 0.4]))
        other = (np.array([-0.2, 0.2, 0.]), np.array([0.25, 0.3, 0.4]))
        rec = set(rpo.recorded_pairs(base))
        cands = [(0., far[0], far[1]), (1., other[0], other[1]), (2., near[0], near[1])]
        ordered = sorted(cands, key=lambda r: 0 if (tuple(np.round(r[1], 4)), tuple(np.round(r[2], 4))) in rec else 1)
        self.assertEqual([c[0] for c in ordered], [2., 0., 1.])
        # the key used by insert_plan.plan_waist_search (TRIM_PLACE_REACH_PAIR_ORDER) is the same expression

    def test_flag_default_off(self):
        from . import insert_plan
        if 'TRIM_PLACE_REACH_PAIR_ORDER' not in os.environ:
            self.assertFalse(insert_plan.REACH_PAIR_ORDER)


if __name__ == '__main__':
    unittest.main()
