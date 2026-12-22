"""Tests for the rule-based regrasp bank builder (development; simulation only; no sim run).

Run: python -m unittest trimstack.test_grasp_bank
Synthetic records and stubs only: the settled pose and the IK check are replaced, so no MuJoCo or workcell is needed.
The bank must be readable by the engine's own `grasps.rank`, which requires a `validated` key on every candidate.
"""
import inspect
import unittest
from pathlib import Path

import numpy as np

from . import grasp_bank as GB
from . import grasps as G


def cand(cid, quality, digit=1.0, rack=5.0):
    return dict(id=cid, quality=quality, sampled_digit_lower_mm=digit, sampled_rack_lower_mm=rack,
                T_part_hand=np.eye(4).tolist(), T_part_pregrasp=np.eye(4).tolist(),
                open=[0.0] * 7, close=[0.1] * 7, approach_m=0.05)


class _Arm:
    def fingers_q(self, _):
        return np.zeros(7)


class TestChoose(unittest.TestCase):
    def test_higher_quality_wins(self):
        vs = [cand('x-c42', 2.0, 9.0), cand('x-c80', 2.5, 1.0)]
        self.assertEqual(GB.choose(vs)['id'], 'x-c80')

    def test_equal_quality_larger_digit_clearance_wins(self):
        vs = [cand('x-c80', 2.0, 1.8), cand('x-c42', 2.0, 4.2), cand('x-c120', 2.0, 1.1)]
        self.assertEqual(GB.choose(vs)['id'], 'x-c42')

    def test_full_tie_broken_by_identifier(self):
        vs = [cand('x-c80', 2.0, 3.0), cand('x-c42', 2.0, 3.0)]
        self.assertEqual(GB.choose(vs)['id'], 'x-c42')

    def test_group_strips_closure_suffix(self):
        g = GB.group([cand('a-1-2-c42', 1.0), cand('a-1-2-c80', 1.0), cand('a-1-3-c42', 1.0)])
        self.assertEqual(sorted(g), ['a-1-2', 'a-1-3'])
        self.assertEqual(len(g['a-1-2']), 2)


class TestAdmitIK(unittest.TestCase):
    def tools(self, settled, ik):
        return settled, ik, _Arm(), np.zeros(7), np.zeros(7)

    def test_pass_and_fail_and_no_fallback(self):
        chosen = [cand('a-1-2-c42', 2.0), cand('a-1-3-c80', 1.5)]

        def settled(part, slot, d1):
            return np.eye(4), 0.0, 0.0

        def ik(arm, start, other, Hp, H, o, c):
            return None if np.allclose(H, np.eye(4)) and len(o) == 7 else 'no seed'

        res, pose = GB.admit_ik('/unused', 'p', 'S', 0.36, chosen, tools=self.tools(settled, ik))
        self.assertEqual(res['a-1-2'], (True, None))
        self.assertEqual(res['a-1-3'], (True, None))
        self.assertEqual(pose['drop_mm'], 0.0)

        def ik_fail(*a):
            return 'no seed'

        res, _ = GB.admit_ik('/unused', 'p', 'S', 0.36, chosen, tools=self.tools(settled, ik_fail))
        self.assertEqual(res['a-1-2'], (False, 'no seed'))

    def test_part_falls_at_d1_fails_every_base(self):
        def settled(part, slot, d1):
            return None, None, None

        res, _ = GB.admit_ik('/unused', 'p', 'S', 0.36, [cand('a-1-2-c42', 2.0), cand('a-1-3-c42', 1.0)],
                             tools=self.tools(settled, lambda *a: None))
        self.assertTrue(all(v == (False, 'part falls at d1') for v in res.values()))

    def test_unusable_candidate_is_a_recorded_fail_not_a_crash(self):
        bad = cand('a-1-2-c42', 2.0)
        del bad['T_part_pregrasp']

        def settled(part, slot, d1):
            return np.eye(4), 0.0, 0.0

        res, _ = GB.admit_ik('/unused', 'p', 'S', 0.36, [bad], tools=self.tools(settled, lambda *a: None))
        self.assertFalse(res['a-1-2'][0])
        self.assertTrue(res['a-1-2'][1].startswith('candidate not usable'))


class TestBankFormat(unittest.TestCase):
    def test_bank_candidates_rank_with_the_engine_rule(self):
        bank = {'candidates': [dict(cand('a-2-1-c42', 2.0), validated=False),
                               dict(cand('a-3-1-c42', 2.5), validated=False)]}
        ranked = G.rank(bank, np.eye(4), limit=5)
        self.assertEqual([c['id'] for c in ranked], ['a-3-1-c42', 'a-2-1-c42'])


class TestSourceHasNoIdentifiers(unittest.TestCase):
    def test_module_source_has_no_grasp_or_slot_literals(self):
        src = Path(GB.__file__).read_text()
        for token in ('part2', 'S07', '114009', '108590'):
            self.assertNotIn(token, src)

    def test_default_rule_parameters(self):
        self.assertEqual(GB.DEFAULT_D1, 0.36)
        self.assertEqual(GB.DEFAULT_REGION, (-0.028, 0.0))
        self.assertIsNone(inspect.signature(G.generate).parameters['region'].default)


if __name__ == '__main__':
    unittest.main()
