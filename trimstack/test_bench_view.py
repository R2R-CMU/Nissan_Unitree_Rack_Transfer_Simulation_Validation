"""Placement bench listing (read only): milestone summaries, tolerance to partial files, store order and caching.
Run with  <runtime python> -B -m unittest trimstack.test_bench_view
Fixtures are synthetic and written to a temporary directory only.
"""
import json, os, tempfile, unittest
from pathlib import Path

from . import bench_view as bv


def full_result(**over):
    d = dict(label='milestone-x-1', slot='D01', seed=9312, placed=False, milestone=True,
             failed=['correct_opening', 'inside', "stand: {'t': 10.3, 'stage': 'failed', 'reason': 'fall'}"],
             executed_plan=dict(stages=['raise trim', 'align at mouth', 'insert'], failure=None),
             reestimate=dict(mode='fused', frames=[dict(t=8.2, truth_evaluation_only=dict(err_mm=1.5, err_deg=0.3)),
                                                   dict(t=8.4, truth_evaluation_only=dict(err_mm=3.25, err_deg=1.25))]),
             no_truth_plan=False)
    d.update(over)
    return d


class SummarizeTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def write(self, name, text):
        p = self.root / name
        p.write_text(text if isinstance(text, str) else json.dumps(text))
        return p

    def test_full_truth_seeded_result(self):
        p = self.write('milestone-x-1.json', full_result())
        r = bv.summarize(p, 'milestone-x-1', 1700000000.0)
        self.assertEqual(r['status'], 'not placed')
        self.assertEqual(r['plan_source'], 'truth-seeded')
        self.assertEqual(r['seed'], 9312)
        self.assertEqual(r['stages'], ['raise trim', 'align at mouth', 'insert'])
        self.assertIsNone(r['execution_failure'])
        self.assertEqual(len(r['failed']), 3)
        self.assertEqual(r['estimator_error'], dict(source='re-estimate frame', err_mm=3.25, err_deg=1.25))
        self.assertFalse(r['part_trace'])
        self.assertEqual(r['store'], 'development')

    def test_no_truth_and_part_trace(self):
        self.write('milestone-y-2_part_trace.json', [])
        self.write('milestone-y-2.json', full_result(no_truth_plan=True, grasp_estimate=dict(
            truth_evaluation_only=dict(err_mm=2.0, err_deg=float('nan')))))
        p = self.root / 'milestone-y-2.json'
        r = bv.summarize(p, 'milestone-y-2', 0.0)
        self.assertEqual(r['plan_source'], 'no-truth')
        self.assertTrue(r['part_trace'])
        self.assertEqual(r['estimator_error'], dict(source='grasp estimate', err_mm=2.0, err_deg=None))

    def test_plan_refused_record(self):
        p = self.write('milestone-z-3.json', dict(label='milestone-z-3', plan_failed='rack or self collision: target'))
        r = bv.summarize(p, 'milestone-z-3', 0.0)
        self.assertEqual(r['status'], 'plan refused')
        self.assertEqual(r['plan_source'], 'not recorded')
        self.assertIsNone(r['seed'])
        self.assertEqual(r['stages'], [])
        self.assertIsNone(r['estimator_error'])

    def test_partial_and_foreign_files_are_skipped(self):
        for body in ['{"placed": tru', '[1, 2]', '"text"', dict(label='other')]:
            p = self.write('milestone-bad-4.json', body)
            self.assertIsNone(bv.summarize(p, 'milestone-bad-4', 0.0), body)
        self.assertIsNone(bv.summarize(self.root / 'milestone-missing-5.json', 'milestone-missing-5', 0.0))

    def test_odd_field_types_do_not_crash(self):
        p = self.write('milestone-odd-6.json', full_result(seed='9312', slot=7, failed='not a list',
                                                          executed_plan=['x'], reestimate=None, placed=1))
        r = bv.summarize(p, 'milestone-odd-6', 0.0)
        self.assertEqual(r['slot'], '?')
        self.assertIsNone(r['seed'])
        self.assertEqual(r['failed'], [])
        self.assertEqual(r['stages'], [])
        self.assertEqual(r['status'], 'unknown')
        self.assertIsNone(r['estimator_error'])

    def test_grasp_estimate_of_wrong_type_does_not_drop_row(self):
        p = self.write('milestone-list-7.json', full_result(grasp_estimate=[1, 2]))
        r = bv.summarize(p, 'milestone-list-7', 0.0)
        self.assertIsNotNone(r)
        self.assertEqual(r['estimator_error']['source'], 're-estimate frame')


class ScannerTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.base = Path(self.tmp.name)
        self.now = [0.0]
        self.scanner = bv.Scanner(ttl=30.0, clock=lambda: self.now[0])
        self.store_a = self.base / 'a'
        self.store_b = self.base / 'b'
        self.store_a.mkdir()
        self.store_b.mkdir()

    def tearDown(self):
        self.tmp.cleanup()

    def put(self, root, name, body):
        (root / name).write_text(body if isinstance(body, str) else json.dumps(body))

    def test_lists_milestones_and_skips_bad_names(self):
        self.put(self.store_a, 'milestone-one-1.json', full_result())
        self.put(self.store_a, 'milestone-one-1_part_trace.json', [])
        self.put(self.store_a, 'milestone-two-2.json', '{"plan_failed": "x"')      # partial
        self.put(self.store_a, 'milestone bad.json', full_result())               # not a valid name
        out = self.scanner.rows([self.store_a])
        self.assertEqual(out['label'], bv.LABEL)
        self.assertEqual([r['id'] for r in out['runs']], ['milestone-one-1'])

    def test_first_store_wins_and_invalid_first_copy_falls_through(self):
        self.put(self.store_a, 'milestone-dup-1.json', full_result(seed=1))
        self.put(self.store_b, 'milestone-dup-1.json', full_result(seed=2))
        self.put(self.store_a, 'milestone-part-2.json', '{')
        self.put(self.store_b, 'milestone-part-2.json', dict(plan_failed='refused'))
        runs = {r['id']: r for r in self.scanner.rows([self.store_a, self.store_b])['runs']}
        self.assertEqual(runs['milestone-dup-1']['seed'], 1)
        self.assertEqual(runs['milestone-part-2']['status'], 'plan refused')

    def test_listing_is_cached_then_refreshed_and_unreadable_root_is_ignored(self):
        self.put(self.store_a, 'milestone-c-1.json', full_result())
        first = self.scanner.rows([self.store_a, self.base / 'missing'])
        self.assertEqual(len(first['runs']), 1)
        self.put(self.store_a, 'milestone-d-2.json', full_result())
        self.assertIs(self.scanner.rows([self.store_a]), first)          # within the TTL: cached listing
        self.now[0] = 31.0
        self.assertEqual(len(self.scanner.rows([self.store_a])['runs']), 2)

    def test_file_change_is_reparsed_and_deleted_file_dropped(self):
        p = self.store_a / 'milestone-e-1.json'
        moved = self.base / 'moved.json'
        self.put(self.store_a, 'milestone-e-1.json', full_result(seed=5))
        self.assertEqual(self.scanner.rows([self.store_a])['runs'][0]['seed'], 5)
        self.put(self.store_a, 'milestone-e-1.json', full_result(seed=7))
        self.now[0] = 40.0
        self.assertEqual(self.scanner.rows([self.store_a])['runs'][0]['seed'], 7)
        os.replace(p, moved)
        self.now[0] = 80.0
        self.assertEqual(self.scanner.rows([self.store_a])['runs'], [])
        self.assertEqual(self.scanner.files, {})


if __name__ == '__main__':
    unittest.main()
