"""Tests for the plan() prefix/tail split, the staged (engine-mode) search and its time budget. Development; gate pending.
Data tests read the recorded seed 9312 inputs and skip when those records are absent."""
import json
import os
import unittest
from pathlib import Path

import numpy as np

from . import transfer_place as tp
from .insert_plan import InsertPlanner, Unreachable

# Recorded seed 9312 plan inputs: set TRIM_TEST_REC to the record folder and TRIM_TEST_LIB to the part1 library JSON.
# The data tests skip when either is unset or missing.
REC = Path(os.environ['TRIM_TEST_REC']) if os.environ.get('TRIM_TEST_REC') else None
LIB = Path(os.environ['TRIM_TEST_LIB']) if os.environ.get('TRIM_TEST_LIB') else None
WRIST = REC / 'wrist_root' if REC is not None else None
HAVE_DATA = bool(REC and LIB and REC.exists() and WRIST.exists() and LIB.exists())


def _inputs():
    from .job import read
    lib = read(LIB)
    cand = [c for c in lib['candidates'] if c['id'] == 'part1-83-66784-c80'][0]
    tr = np.load(REC / 'trajectory.npz')
    ti = tr['time']
    row = lambda t: tr['qpos'][int(np.argmin(np.abs(ti - t)))][7:50].copy()
    q = row(59.8)
    q[15:22] = row(18.028)[15:22]
    with open(REC / 'inhand_dock.json') as f:
        T = np.asarray(json.load(f)['in_hand']['T_wrist_part'], float)
    return cand, q, T


def _planner(te=(0.85, 0.47, 0.2)):
    base = tp.base_estimate(0.4813, 0.0955, 0.1155)
    return InsertPlanner(WRIST, 'D01', base, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array(te),
                         z_c=tp.PLACE_ZC_PART1_D01, part_id='part1')


@unittest.skipUnless(HAVE_DATA, 'recorded seed 9312 inputs absent')
class SplitReuse(unittest.TestCase):
    def test_prefix_serves_tails_and_matches_plan(self):
        cand, q, T = _inputs()
        q50 = np.r_[np.zeros(7), q]
        kw = dict(tp.PLACE_SETTINGS)
        nudge = dict(retract_nudge_m=.006, retract_nudge_dir=np.array([0., 0., -1.]))
        ref = _planner().plan(q50, T, cand, **dict(kw, **nudge))
        pl = _planner()
        st = pl._plan_prefix(q_hold=q50, T_wrist_part=T, candidate=cand, **dict(kw, **nudge))
        a = pl._plan_tail(dict(st))
        b = pl._plan_tail(dict(st))          # the same prefix serves a second tail
        for segs in (a, b):
            self.assertEqual([s[0] for s in segs], [s[0] for s in ref])
            for x, y in zip(segs, ref):
                self.assertEqual(x[1], y[1])
                np.testing.assert_array_equal(x[2], y[2])
                np.testing.assert_array_equal(x[3], y[3])


@unittest.skipUnless(HAVE_DATA, 'recorded seed 9312 inputs absent')
class StagedSearch(unittest.TestCase):
    def test_budget_refusal_is_clean(self):
        cand, q, T = _inputs()
        pl = _planner(te=(0.85, 0.3, 0.4))
        with self.assertRaises(Unreachable) as cm:
            pl.plan_staged_search(np.r_[np.zeros(7), q], T, cand, budget_s=0.0, **tp.PLACE_SETTINGS)
        self.assertIn('planning budget exceeded', str(cm.exception))
        self.assertEqual(pl.torso_end.tolist(), [0.85, 0.3, 0.4])   # torso restored after the refusal

    def test_nudge_options_order(self):
        cand, q, T = _inputs()
        pl = _planner()
        st = pl._plan_prefix(q_hold=np.r_[np.zeros(7), q], T_wrist_part=T, candidate=cand, **tp.PLACE_SETTINGS)
        opts, _normal = pl._nudge_options(st)
        self.assertEqual(len(opts), 20)                       # 18 grid options, the configured nudge and the no-nudge option
        self.assertAlmostEqual(opts[0][0], float(tp.PLACE_SETTINGS['retract_nudge_m']))   # configured nudge first
        self.assertIsNone(opts[-1][1])                        # no-nudge option last
        self.assertEqual(len({(round(m, 6), None if d is None else tuple(np.round(d, 6))) for m, d in opts}), 20)


class DefaultOff(unittest.TestCase):
    def test_flags_default_off(self):
        from . import insert_plan
        if 'TRIM_PLACE_STAGED_SEARCH' not in os.environ:
            self.assertFalse(tp.STAGED_SEARCH)
        if 'TRIM_PLACE_REACH_PAIR_ORDER' not in os.environ:
            self.assertFalse(insert_plan.REACH_PAIR_ORDER)


if __name__ == '__main__':
    unittest.main()
