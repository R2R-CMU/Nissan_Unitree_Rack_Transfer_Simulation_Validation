"""Unit tests (synthetic data only) for the calibrated-study bookkeeping: the scorer's denominators and need rule,
the job check against jobs_for(split), and the batch aggregator (39bs review B2 and M1)."""
import importlib.util
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]))   # repo root, for the job list of the driver
import head_cal_aggregate as agg  # noqa: E402

_spec = importlib.util.spec_from_file_location('head_cal_score', HERE / 'head_cal_score.py')
score = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(score)


def _row(i, ok, why='ok', shift=None, ex=0.5, ey=0.5, eyaw=0.01):
    rec = dict(split='dev', posture='P1', stand=0.0, cell=13, dy_shift=0., draw=i, shift=shift if shift is not None else i,
               opening=None, arm='calibrated', time_s=0.1)
    row = dict(rec=rec, ok=ok, why=why)
    if ok:
        row.update(ex=ex, ey=ey, eyaw=eyaw, ep=ey + 500. * (eyaw * 3.14159 / 180.))
    return row


class ScorerDenominators(unittest.TestCase):
    def test_one_accepted_and_nine_failed_is_not_met(self):
        rows = [_row(0, True)] + [_row(i, False, 'no_calibration:failed') for i in range(1, 10)]
        cells = score.need_per_group(rows, lambda r: (r['posture'], r['stand'], r['cell']))
        cell = cells[str((('P1', 0.0, 13)))]
        self.assertEqual(cell['n_jobs'], 10)
        self.assertEqual(cell['n_no_calibration'], 9)
        self.assertAlmostEqual(cell['refusal_rate'], 0.9)
        self.assertAlmostEqual(cell['refusal_rate_evaluated_only'], 0.0)
        self.assertIsNone(cell['met'])                         # never met on the reduced denominator alone
        self.assertFalse(cell['met_full_denominator'])

    def test_complete_cell_can_be_met(self):
        rows = [_row(i, True) for i in range(10)]
        cells = score.need_per_group(rows, lambda r: (r['posture'], r['stand'], r['cell']))
        cell = cells[str(('P1', 0.0, 13))]
        self.assertIs(cell['met'], True)
        self.assertEqual(cell['n_shifts'], 10)

    def test_stats_count_failed_jobs_in_the_refusal_rate(self):
        rows = [_row(0, True), _row(1, False, 'frames_disagree'), _row(2, False, 'no_calibration:not_run')]
        st = score.stats_of(rows)
        self.assertEqual((st['n_jobs'], st['n_no_calibration'], st['n_evaluated'], st['accepted']), (3, 1, 2, 1))
        self.assertAlmostEqual(st['refusal_rate'], 2 / 3)
        self.assertAlmostEqual(st['refusal_rate_evaluated_only'], 0.5)

    def test_admissible_share_uses_all_jobs(self):
        rows = [_row(0, True)] + [_row(i, False, 'no_calibration:failed') for i in range(1, 4)]
        ok, st = score.admissible(rows)
        self.assertFalse(ok)                                   # 1 of 4 accepted is below the 50 percent share

    def test_job_check_counts_expected_and_flags_duplicates(self):
        from validation.insert_tail_study import head_cal_study as hcs
        n_expected = len(hcs.jobs_for('dev'))
        raw = dict(split='dev', posture='P1', stand=0.0, cell=13, dy_shift=0., draw=0, shift=0, opening=None,
                   arm='calibrated')
        chk = score.check_jobs([dict(raw), dict(raw)], 'dev')['calibrated']
        self.assertEqual(chk['n_expected'], n_expected)
        self.assertEqual(chk['n_rows'], 2)
        self.assertEqual(chk['duplicates'], 1)
        # cell 13 of the dev split is not a dev job (the dev split takes the even cells): both rows are extra
        self.assertEqual(chk['extra'], 2)
        self.assertEqual(chk['missing'], n_expected)

    def test_scorer_refuses_an_incomplete_job_set(self):
        import tempfile
        import json
        raw = dict(split='dev', posture='P1', stand=0.0, cell=13, dy_shift=0., draw=0, shift=0, opening=None,
                   arm='calibrated', ok=True, reason='ok')
        with tempfile.TemporaryDirectory() as tmp:
            dev = Path(tmp) / 'dev.jsonl'
            test = Path(tmp) / 'test.jsonl'
            dev.write_text(json.dumps(raw) + '\n')
            test.write_text('')
            old = sys.argv
            sys.argv = ['head_cal_score.py', '--dev', str(dev), '--test', str(test)]
            try:
                with self.assertRaises(SystemExit):
                    score.main()
            finally:
                sys.argv = old



class Aggregator(unittest.TestCase):
    def _ev(self, shift, ok, reason=None):
        from trimstack import head_calibration as hc
        e = dict(shift=shift, ok=ok, attempts_used=1 if ok else 3, time_s=10.0 + shift,
                 estimator_sha256=hc.ESTIMATOR_SHA256,
                 log=[dict(attempt=0, ok=ok, converged=True, qa=dict(median_mm=1.0))] if ok else
                 [dict(attempt=2, ok=False, reason=reason or 'too_few_arm_pixels', time_s=1.0)])
        if ok:
            e.update(truth=dict(rot_deg=0.01 * (shift + 1), trans_mm=0.1,
                                point={'axis_0.6m_mm': 0.1, 'axis_1.2m_mm': 0.2}),
                     qa=dict(median_mm=1.0, max_mm=2.0), hand_relative=dict(median_mm=0.5, p95_mm=1.0))
        return e

    def _store(self, tmp, shifts, ok_fn, policy=True):
        import json
        from trimstack import head_calibration as hc
        (Path(tmp) / 'batch_manifest.json').write_text(json.dumps(dict(model_sha256='m' * 64)))
        for s in shifts:
            ok = ok_fn(s)
            (Path(tmp) / ('cal_%d_eval.json' % s)).write_text(json.dumps(self._ev(s, ok)))
            if ok and policy:
                (Path(tmp) / ('cal_%d.json' % s)).write_text(json.dumps(dict(
                    schema=hc.SCHEMA, estimator_sha256=hc.ESTIMATOR_SHA256, model_sha256='m' * 64,
                    qa=dict(passed=True))))

    def test_counts_reasons_and_labels_percentiles(self):
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            self._store(tmp, range(50), lambda s: s % 5 != 0)
            evals = agg.load_evals(tmp, range(50))
        res = agg.aggregate(evals, exclude=(0, 7))
        self.assertEqual(res['all']['n_shifts'], 50)
        self.assertEqual(res['all']['ok'], sum(1 for s in range(50) if s % 5 != 0))
        self.assertEqual(res['all']['failure_reasons'], {'too_few_arm_pixels': 10})
        self.assertTrue(res['all']['percentiles']['rot_deg']['label'].startswith('accepted only, n='))
        self.assertEqual(res['without_excluded']['excluded'], [0, 7])
        self.assertEqual(res['without_excluded']['n_shifts'], 48)

    def test_missing_shift_is_an_error(self):
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            self._store(tmp, range(49), lambda s: True)
            with self.assertRaises(SystemExit) as cm:
                agg.load_evals(tmp, range(50))
            self.assertIn('[49]', str(cm.exception))

    def test_wrong_estimator_hash_stops_aggregation(self):
        import tempfile
        import json
        with tempfile.TemporaryDirectory() as tmp:
            self._store(tmp, range(50), lambda s: True)
            p = Path(tmp) / 'cal_3_eval.json'
            d = json.loads(p.read_text())
            d['estimator_sha256'] = '0' * 64
            p.write_text(json.dumps(d))
            with self.assertRaises(SystemExit):
                agg.load_evals(tmp, range(50))

    def test_ok_without_policy_record_is_not_accepted(self):
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            self._store(tmp, range(50), lambda s: True, policy=False)
            evals = agg.load_evals(tmp, range(50))
        res = agg.aggregate(evals)
        self.assertEqual(res['all']['ok'], 0)
        self.assertEqual(res['all']['failure_reasons'], {'policy_record_missing': 50})


if __name__ == '__main__':
    unittest.main()
