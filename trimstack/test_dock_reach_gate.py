"""Dock reach gate (TRIM_DOCK_REACH_GATE, default off): lookup tests on the carry-start reach table. No simulator."""
import json
import os
import unittest

import numpy as np

from . import dock_reach_gate as g

TABLE = json.load(open(g.TABLE_PATH))


def _cells(tilt_key):
    return TABLE['tilts'][tilt_key]['plannable_cells']


class ReachGateTests(unittest.TestCase):
    def test_flag_default_off(self):
        if 'TRIM_DOCK_REACH_GATE' not in os.environ:
            self.assertIs(g.REACH_GATE_ON, False)

    def test_table_counts(self):
        self.assertEqual(TABLE['tilts']['carry_pitch_-1.9_roll_+1.0']['n_plannable'], 136)
        self.assertEqual(TABLE['tilts']['carry_pitch_+3.8_roll_-1.9']['n_plannable'], 107)
        for v in TABLE['tilts'].values():
            self.assertEqual(len(v['plannable_cells']), v['n_plannable'])

    def test_every_listed_cell_is_plannable(self):
        for key, (p, r) in {'carry_pitch_-1.9_roll_+1.0': (-1.9, 1.0),
                            'carry_pitch_+3.8_roll_-1.9': (3.8, -1.9)}.items():
            for c in _cells(key):
                v, _ = g.plannable(c[0], c[1], np.radians(c[2]), p, r)
                self.assertIs(v, True, (key, c))

    def test_unlisted_grid_cell_is_not_plannable(self):
        listed = {tuple(np.round(c, 6)) for c in _cells('carry_pitch_-1.9_roll_+1.0')}
        for r in (-0.1, -0.05, 0.0, 0.05, 0.1):
            for la in np.arange(-0.15, 0.1501, 0.025):
                for y in (-8, -4, 0, 4, 8):
                    if (round(r, 6), round(la, 6), float(y)) in listed:
                        continue
                    v, _ = g.plannable(r, la, np.radians(y), -1.9, 1.0)
                    self.assertIs(v, False, (r, la, y))

    def test_nearest_cell_rounding(self):
        v1, w1 = g.plannable(0.0, 0.0, 0.0, -1.9, 1.0)
        v2, w2 = g.plannable(0.004, 0.003, np.radians(0.5), -1.9, 1.0)
        self.assertEqual((v1, w1), (v2, w2))
        self.assertEqual(w1, 'cell (0.0, 0.0, 0.0)')
        # boundary: 0.1249 snaps to 0.1 (inside), 0.1251 is past half a step (outside)
        self.assertEqual(g.plannable(0.1249, 0.0, 0.0, -1.9, 1.0)[1], 'cell (0.1, 0.0, 0.0)')
        self.assertIs(g.plannable(0.1251, 0.0, 0.0, -1.9, 1.0)[0], False)

    def test_non_finite_input_is_unknown(self):
        self.assertIsNone(g.plannable(0.0, 0.0, 0.0, float('nan'), 1.0)[0])
        self.assertIsNone(g.plannable(float('nan'), 0.0, 0.0, -1.9, 1.0)[0])
        self.assertIsNone(g.plannable(0.0, float('inf'), 0.0, -1.9, 1.0)[0])

    def test_out_of_grid_is_not_plannable(self):
        v, why = g.plannable(0.2, 0.0, 0.0, -1.9, 1.0)
        self.assertIs(v, False)
        self.assertEqual(why, 'outside reach grid')
        v, _ = g.plannable(0.0, 0.3, 0.0, -1.9, 1.0)
        self.assertIs(v, False)
        v, _ = g.plannable(0.0, 0.0, np.radians(20), -1.9, 1.0)
        self.assertIs(v, False)

    def test_tilt_selection_and_unknown(self):
        a = set(map(tuple, _cells('carry_pitch_-1.9_roll_+1.0')))
        b = set(map(tuple, _cells('carry_pitch_+3.8_roll_-1.9')))
        only_b = sorted(b - a)[0]
        only_a = sorted(a - b)[0]
        self.assertIs(g.plannable(only_b[0], only_b[1], np.radians(only_b[2]), 3.8, -1.9)[0], True)
        self.assertIs(g.plannable(only_b[0], only_b[1], np.radians(only_b[2]), -1.9, 1.0)[0], False)
        self.assertIs(g.plannable(only_a[0], only_a[1], np.radians(only_a[2]), -1.9, 1.0)[0], True)
        self.assertIs(g.plannable(only_a[0], only_a[1], np.radians(only_a[2]), 3.8, -1.9)[0], False)
        v, why = g.plannable(0.0, 0.0, 0.0, 20.0, 0.0)    # far from every measured tilt
        self.assertIsNone(v)
        self.assertEqual(why, 'tilt outside measured set')


if __name__ == '__main__':
    unittest.main()
