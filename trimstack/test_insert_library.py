"""Unit tests for the destination-feasible library stage. Stubs only: no simulator, no TRIM_ROOT.

Run: python -m unittest trimstack.test_insert_library
"""
import ast
import json
import re
import tempfile
import unittest
from pathlib import Path

from trimstack import insert_library as il


def _cands(prefix, n):
    return [{'id': '%s-%d' % (prefix, i)} for i in range(n)]


class RunStage(unittest.TestCase):
    def _run(self, batches, source, dest, **kw):
        calls = {'source': 0, 'dest': 0}

        def src(c):
            calls['source'] += 1
            return source(c)

        def dst(c):
            calls['dest'] += 1
            return dest(c)

        out = il.run_stage(batches, src, dst, **kw)
        return out, calls

    def test_keeps_until_target_and_stops(self):
        batches = [(1, _cands('a', 5), 100), (2, _cands('b', 5), 100)]
        out, calls = self._run(batches, lambda c: {'passed': True}, lambda c: {'feasible': True},
                               target=3, draw_budget=10**6)
        self.assertEqual(out['survivors'], ['a-0', 'a-1', 'a-2'])
        self.assertEqual(out['stopped'], 'target')
        self.assertEqual(calls['dest'], 3)

    def test_budget_counts_draws_not_candidates(self):
        batches = [(1, _cands('a', 2), 500), (2, _cands('b', 2), 500), (3, _cands('c', 2), 500)]
        out, _ = self._run(batches, lambda c: {'passed': False, 'reason': 'x'}, lambda c: {'feasible': True},
                           target=1, draw_budget=1000)
        self.assertEqual(out['stopped'], 'budget')
        self.assertEqual(out['draws_used'], 1000)
        self.assertEqual(out['survivors'], [])

    def test_budget_checked_before_a_batch(self):
        out, calls = self._run([(1, _cands('a', 2), 100000)], lambda c: {'passed': True},
                               lambda c: {'feasible': True}, target=9, draw_budget=50000)
        self.assertEqual(out['stopped'], 'budget')
        self.assertEqual(calls['source'], 0)

    def test_exhausted_when_no_budget_or_target_hit(self):
        out, _ = self._run([(1, _cands('a', 2), 10)], lambda c: {'passed': True}, lambda c: {'feasible': False},
                           target=5, draw_budget=100)
        self.assertEqual(out['stopped'], 'exhausted')

    def test_source_refusal_skips_destination_and_is_recorded(self):
        out, calls = self._run([(1, _cands('a', 3), 3)],
                               lambda c: {'passed': c['id'] != 'a-1', 'reason': 'rack or self collision: r1'},
                               lambda c: {'feasible': True}, target=9, draw_budget=10)
        self.assertEqual(calls['dest'], 2)
        refused = [r for r in out['records'] if r['id'] == 'a-1'][0]
        self.assertFalse(refused['kept'])
        self.assertEqual(refused['refused_by'], 'source')
        self.assertIn('source: rack or self collision: r1', out['refused'])

    def test_destination_refusal_recorded_with_planner_reason(self):
        out, _ = self._run([(1, _cands('a', 2), 2)], lambda c: {'passed': True},
                           lambda c: {'feasible': False, 'reason': 'rack or self collision: target_row1_shelf'},
                           target=9, draw_budget=10)
        self.assertEqual(out['survivors'], [])
        self.assertTrue(all(r['refused_by'] == 'destination' for r in out['records']))

    def test_margins_recorded_for_every_kept_candidate(self):
        dest = {'feasible': True, 'partrack_min_mm': -2.6, 'hand_rack_min_mm': 3.0}
        out, _ = self._run([(1, _cands('a', 1), 1)], lambda c: {'passed': True}, lambda c: dict(dest),
                           target=1, draw_budget=10)
        self.assertEqual(out['records'][0]['dest']['partrack_min_mm'], -2.6)
        self.assertTrue(out['records'][0]['kept'])

    def test_bench_gate_only_when_required(self):
        bench = lambda c: {'passed': False}
        out, _ = self._run([(1, _cands('a', 2), 2)], lambda c: {'passed': True}, lambda c: {'feasible': True},
                           target=9, draw_budget=10, bench_test=bench, require_bench=False)
        self.assertEqual(len(out['survivors']), 2)
        self.assertIn('bench', out['records'][0])
        out, _ = self._run([(1, _cands('a', 2), 2)], lambda c: {'passed': True}, lambda c: {'feasible': True},
                           target=9, draw_budget=10, bench_test=bench, require_bench=True)
        self.assertEqual(out['survivors'], [])
        self.assertEqual(out['records'][0]['refused_by'], 'bench')

    def test_margin_gate_only_when_required(self):
        dest = lambda c: {'feasible': True, 'partrack_min_mm': -2.6, 'hand_rack_min_mm': 3.0}
        out, _ = self._run([(1, _cands('a', 1), 1)], lambda c: {'passed': True}, dest, target=9, draw_budget=10,
                           require_margin=False)
        self.assertEqual(out['survivors'], ['a-0'])
        out, _ = self._run([(1, _cands('a', 1), 1)], lambda c: {'passed': True}, dest, target=9, draw_budget=10,
                           require_margin=True, margin_ok=il.margin_met)
        self.assertEqual(out['survivors'], [])
        self.assertEqual(out['records'][0]['refused_by'], 'margin')


class MarginAndWrite(unittest.TestCase):
    def test_margin_met(self):
        self.assertTrue(il.margin_met({'partrack_min_mm': 0.0, 'hand_rack_min_mm': 1.2}))
        self.assertFalse(il.margin_met({'partrack_min_mm': -2.6, 'hand_rack_min_mm': 1.2}))
        self.assertFalse(il.margin_met({'partrack_min_mm': 1.0, 'hand_rack_min_mm': None}))

    def test_write_refuses_existing_path_and_writes_fresh(self):
        result = {'survivors': ['x'], 'records': [], 'refused': {}, 'draws_used': 5, 'stopped': 'budget'}
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'lib.json'
            il.write_library(p, result, dict(part_id='p', source_slot='S', dest_slot='D'))
            body = json.loads(p.read_text())
            self.assertEqual(body['survivors'], ['x'])
            self.assertEqual(body['candidates'], [])
            self.assertEqual(body['schema'], il.SCHEMA)
            with self.assertRaises(FileExistsError):
                il.write_library(p, result, dict(part_id='p', source_slot='S', dest_slot='D'))


class NoHardCodedIds(unittest.TestCase):
    def test_module_names_no_part_slot_or_grasp(self):
        src = Path(il.__file__).read_text()
        tree = ast.parse(src)
        literals = [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)]
        bad = [s for s in literals if re.search(r'part\d+|\b[SD]\d{2}\b|part1-\d+-\d+', s)]
        self.assertEqual(bad, [])


if __name__ == '__main__':
    unittest.main()
