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


class OracleTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_oracle_row_refused_replan_and_fall(self):
        body = full_result(no_truth_plan=False, oracle_diagnostic='oracle diagnostic, not policy (uses true part pose)',
                           reestimate=dict(action='replan refused: remaining segments run as planned',
                                           replan_reason='retract reversed: no common opening'),
                           stand=dict(fall_t=10.569, stand_fail=dict(t=10.34, stage='failed', reason='fall (sensor tilt)')))
        p = self.root / 'oracle-replan-9312.json'
        p.write_text(json.dumps(body))
        r = bv.summarize(p, 'oracle-replan-9312', 0.0)
        self.assertEqual(r['kind'], 'oracle')
        self.assertEqual(r['label'], bv.ORACLE_LABEL)
        self.assertEqual(r['replan'], dict(refused=True, action='replan refused: remaining segments run as planned',
                                           reason='retract reversed: no common opening'))
        self.assertEqual(r['fall'], dict(failure=dict(t=10.34, reason='fall (sensor tilt)'), fall_t=10.569))

    def test_marker_makes_any_file_an_oracle_row(self):
        p = self.root / 'milestone-orc.json'
        p.write_text(json.dumps(full_result(oracle_diagnostic=bv.ORACLE_LABEL)))
        r = bv.summarize(p, 'milestone-orc', 0.0)
        self.assertEqual((r['kind'], r['label']), ('oracle', bv.ORACLE_LABEL))

    def test_paths_in_free_text_are_redacted(self):
        p = self.root / 'milestone-path-1.json'
        p.write_text(json.dumps(dict(plan_failed='open /opt/stores/run-dev-x/y failed')))
        r = bv.summarize(p, 'milestone-path-1', 0.0)
        self.assertNotIn('/opt/', r['plan_refused'])
        self.assertNotIn('run-dev-x', r['plan_refused'])

    def test_policy_row_kind_and_no_fall_record(self):
        p = self.root / 'milestone-p-1.json'
        p.write_text(json.dumps(full_result()))
        r = bv.summarize(p, 'milestone-p-1', 0.0)
        self.assertEqual((r['kind'], r['label']), ('policy', bv.LABEL))
        self.assertIsNone(r['replan'])
        self.assertIsNone(r['fall'])

    def test_scan_lists_oracle_and_skips_its_part_trace(self):
        store = self.root / 's'
        store.mkdir()
        (store / 'oracle-replan-9312.json').write_text(json.dumps(full_result()))
        (store / 'oracle-replan-9312_part_trace.json').write_text('[]')
        (store / 'milestone-q-2.json').write_text(json.dumps(full_result()))
        out = bv.Scanner().rows([store])
        self.assertEqual(sorted((r['id'], r['kind']) for r in out['runs']),
                         [('milestone-q-2', 'policy'), ('oracle-replan-9312', 'oracle')])
        self.assertEqual(out['oracle_label'], bv.ORACLE_LABEL)


class ContentDiscoveryTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.store = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_any_json_with_bench_keys_is_listed_by_content(self):
        (self.store / 'slowraise-policy-9312.json').write_text(json.dumps(full_result()))
        (self.store / 'slowraise-oracle-9312.json').write_text(json.dumps(full_result(oracle_diagnostic=bv.ORACLE_LABEL)))
        out = {r['id']: r['kind'] for r in bv.Scanner().rows([self.store])['runs']}
        self.assertEqual(out, {'slowraise-policy-9312': 'policy', 'slowraise-oracle-9312': 'oracle'})

    def test_logs_traces_and_unrelated_json_are_skipped(self):
        (self.store / 'run-log.json').write_text(json.dumps(full_result()))
        (self.store / 'x_part_trace.json').write_text(json.dumps(full_result()))
        (self.store / 'config.json').write_text(json.dumps(dict(slot='S13', seed=1)))
        (self.store / 'big-other.json').write_text(json.dumps(dict(filler=['x' * 1000] * 200)))   # large, no bench keys
        self.assertEqual(bv.Scanner().rows([self.store])['runs'], [])
        self.assertFalse(bv.head_says_bench(self.store / 'big-other.json'))

    def test_raise_creep_and_base_error_fields(self):
        p = self.store / 'slowraise-policy-9312.json'
        p.write_text(json.dumps(full_result(raise_path=dict(seconds=3.3, samples=40),
                                            base_comp=dict(log=[[11.8, 121.105, 22.907, True, 'capped at the bound'],
                                                                [12.82, 165.1, 23.3, True, 'x']], plan_t_s=4.7),
                                            static_hold_stages=[dict(stage='hold', slip_last1s_creep_mm=0.42),
                                                                dict(stage='hold2', slip_last1s_creep_mm=0.9)])))
        r = bv.summarize(p, 'slowraise-policy-9312', 0.0)
        self.assertEqual(r['raise_s'], 3.3)
        self.assertEqual(r['creep_mm'], 0.9)
        self.assertEqual(r['base_error'], dict(none=False, t=11.8, mm=121.105, deg=22.907, capped=True, note='capped at the bound'))

    def test_missing_fields_are_none(self):
        p = self.store / 'milestone-plain-1.json'
        p.write_text(json.dumps(full_result(base_comp=dict(log=[]), static_hold_stages=None)))
        r = bv.summarize(p, 'milestone-plain-1', 0.0)
        self.assertIsNone(r['raise_s'])
        self.assertIsNone(r['creep_mm'])
        self.assertEqual(r['base_error'], dict(none=True))
        q = self.store / 'milestone-plain-2.json'
        q.write_text(json.dumps(full_result(static_hold_stages=5, base_comp=None, raise_path=dict(seconds=10 ** 400))))
        r2 = bv.summarize(q, 'milestone-plain-2', 0.0)
        self.assertIsNone(r2['creep_mm'])
        self.assertIsNone(r2['base_error'])
        self.assertIsNone(r2['raise_s'])

    def test_diagnostic_instruments_are_not_listed(self):
        (self.store / 'diag-rigid-9312.json').write_text(json.dumps(full_result(diag_label='diagnostic instrument; not a result', placed=None, scored=False)))
        self.assertEqual(bv.Scanner().rows([self.store])['runs'], [])


if __name__ == '__main__':
    unittest.main()
