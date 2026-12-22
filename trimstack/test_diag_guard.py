"""Diagnostic-solver runs must never score: gate1 summariser and evidence report refuse them."""
import importlib.util, json, pathlib, sys, tempfile, unittest

from trimstack import diag_guard, evidence

REPO = pathlib.Path(__file__).resolve().parents[1]
LABEL = 'diagnostic solver, not valid for any gate'


def load_gate1():
    spec = importlib.util.spec_from_file_location('gate1_under_test', REPO / 'validation/gate1_stick/gate1.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class GuardTest(unittest.TestCase):
    def test_clean_run_passes(self):
        self.assertEqual(diag_guard.diagnostic_marks(audit={'retention_screen': True}, state={}, config={'solver': 'stick'}), [])
        diag_guard.refuse_if_diagnostic('clean', audit={'retention_screen': True}, state={}, config={})

    def test_each_record_marks(self):
        self.assertEqual(diag_guard.diagnostic_marks(audit={'solver_label': LABEL}), ['audit'])
        self.assertEqual(diag_guard.diagnostic_marks(state={'solver_label': LABEL}), ['state'])
        self.assertEqual(diag_guard.diagnostic_marks(config={'solver_diag': {'label': LABEL, 'impratio': 50.}}), ['config'])

    def test_refuses_with_label(self):
        with self.assertRaises(diag_guard.DiagnosticRunRefused) as cm:
            diag_guard.refuse_if_diagnostic('r1', audit={'solver_label': LABEL, 'retention_screen': True})
        self.assertIn(LABEL, str(cm.exception))


class Gate1Test(unittest.TestCase):
    def test_labelled_run_stops_summary_and_clean_run_scores(self):
        gate1 = load_gate1()
        ids = [t['id'] for t in gate1.trial_list('stick', False)]
        with tempfile.TemporaryDirectory() as tmp:
            tmp = pathlib.Path(tmp)
            import os
            old = os.environ.get('TRIM_RUNS')
            os.environ['TRIM_RUNS'] = str(tmp)
            gate1.HERE = tmp            # results file goes to the temp directory, never to the archive
            try:
                # labelled first trial: summary must refuse
                (tmp / ids[0]).mkdir()
                (tmp / ids[0] / 'audit.json').write_text(json.dumps({'retention_screen': True, 'solver_label': LABEL}))
                with self.assertRaises(SystemExit) as cm:
                    gate1.summarise('stick')
                self.assertIn('REFUSED', str(cm.exception))
                self.assertFalse(any(tmp.glob('results-*.json')))
                # clean record: no refusal, row counted as a normal trial
                (tmp / ids[0] / 'audit.json').write_text(json.dumps({'retention_screen': True}))
                gate1.summarise('stick')
                out = json.loads((tmp / 'results-stick.json').read_text())
                self.assertEqual(out['trials'][0]['passed'], True)
            finally:
                if old is None:
                    os.environ.pop('TRIM_RUNS', None)
                else:
                    os.environ['TRIM_RUNS'] = old


class EvidenceTest(unittest.TestCase):
    def _store(self, tmp, label):
        run = tmp / 'run1'
        run.mkdir()
        cfg = dict(revision='x', slot='S15', profile='standard', seed=1, backend='native', stock=True, depth=True,
                   solver_diag=dict(label=LABEL, impratio=50.) if label else None)
        state = dict(state='review', audit=dict(retention_screen=True, **({'solver_label': LABEL} if label else {})))
        if label:
            state['solver_label'] = LABEL
        (run / 'config.json').write_text(json.dumps(cfg))
        (run / 'state.json').write_text(json.dumps(state))
        return tmp

    def test_report_refuses_labelled_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = pathlib.Path(tmp)
            old = evidence.STORE
            evidence.STORE = self._store(tmp, label=True)
            try:
                with self.assertRaises(diag_guard.DiagnosticRunRefused):
                    evidence.one('run1')
            finally:
                evidence.STORE = old

    def test_report_accepts_clean_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = pathlib.Path(tmp)
            old = evidence.STORE
            evidence.STORE = self._store(tmp, label=False)
            try:
                self.assertEqual(evidence.one('run1')['run'], 'run1')
            finally:
                evidence.STORE = old


if __name__ == '__main__':
    unittest.main()
