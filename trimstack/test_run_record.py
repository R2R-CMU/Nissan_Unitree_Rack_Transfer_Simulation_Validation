import json
import os
import tempfile
import unittest
from pathlib import Path

from trimstack import run_record as R


class EnvironmentRecord(unittest.TestCase):
    def test_all_trim_names_and_path_values_reduced(self):
        env = {'TRIM_ROOT': '/example/workcell', 'TRIM_RUNS': '/example/run-store-a', 'TRIM_DEST_WINDOW_BAND': '1',
               'TRIM_NEW_UNKNOWN_KNOB': 'yes', 'HOME': '/example', 'MUJOCO_GL': 'egl', 'TRIM_API_KEY': 'abc'}
        rec = R.environment(env)
        self.assertEqual(rec['TRIM_ROOT'], {'path': 'TRIM_ROOT'})
        self.assertEqual(rec['TRIM_RUNS'], {'path': 'TRIM_RUNS'})
        self.assertEqual(rec['TRIM_DEST_WINDOW_BAND'], '1')
        self.assertEqual(rec['TRIM_NEW_UNKNOWN_KNOB'], 'yes')
        self.assertEqual(rec['TRIM_API_KEY'], '<redacted>')
        self.assertEqual(rec['MUJOCO_GL'], 'egl')
        self.assertNotIn('HOME', rec)
        self.assertNotIn('/example', json.dumps(rec))


class Compare(unittest.TestCase):
    def test_missing_record_is_unknown_not_same(self):
        self.assertEqual(R.compare(None, {'a': 1})[0], False)
        self.assertEqual(R.compare({'a': 1}, None)[0], False)

    def test_one_differing_key_refused(self):
        same, diffs = R.compare({'a': '1', 'b': '2'}, {'a': '1', 'b': '3'})
        self.assertFalse(same)
        self.assertEqual(diffs, ['b'])

    def test_missing_key_on_one_side_refused(self):
        same, diffs = R.compare({'a': '1'}, {'a': '1', 'TRIM_DEST_LOG': '1'})
        self.assertFalse(same)
        self.assertEqual(diffs, ['TRIM_DEST_LOG'])

    def test_identical_records_with_different_store_path_pass(self):
        e1 = R.environment({'TRIM_RUNS': '/example/run-store-a', 'TRIM_ROOT': '/w'})
        e2 = R.environment({'TRIM_RUNS': '/example/run-store-b', 'TRIM_ROOT': '/w'})
        self.assertEqual(R.compare(e1, e2), (True, []))


class FolderCompare(unittest.TestCase):
    def make(self, root, env, effective, with_record=True):
        f = Path(root)
        f.mkdir(parents=True, exist_ok=True)
        (f / 'config.json').write_text(json.dumps({'environment': env} if with_record else {}))
        events = [{'t': 0.0, 'event': 'window band'}]
        if effective is not None:
            events.append({'t': 0.0, 'event': 'settings', 'effective': effective})
        (f / 'dest_log.json.retry.json').write_text(json.dumps({'retry': events}))
        return f

    def test_folder_pair(self):
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            a = self.make(t / 'a', {'TRIM_DEST_WINDOW_BAND': '1'}, {'window': [0.03, 0.05]})
            b = self.make(t / 'b', {'TRIM_DEST_WINDOW_BAND': '1'}, {'window': [0.03, 0.05]})
            c = self.make(t / 'c', {'TRIM_DEST_WINDOW_BAND': '0'}, {'window': [0.03, 0.05]})
            d = self.make(t / 'd', {'TRIM_DEST_WINDOW_BAND': '1'}, None)
            e = self.make(t / 'e', {}, None, with_record=False)
            self.assertEqual(R.compare_folders(a, b), (True, []))
            same, diffs = R.compare_folders(a, c)
            self.assertFalse(same)
            self.assertEqual(diffs, ['env:TRIM_DEST_WINDOW_BAND'])
            self.assertFalse(R.compare_folders(a, d)[0])
            self.assertFalse(R.compare_folders(a, e)[0])


if __name__ == '__main__':
    unittest.main()


class ReviewFixes(unittest.TestCase):
    def test_numeric_values_are_values_not_paths(self):
        rec = R.environment({'TRIM_PI_KP': '.5', 'TRIM_PI_KI': '.8', 'TRIM_DEST_LAT_GAIN': '1.35'})
        self.assertEqual(rec['TRIM_PI_KP'], '.5')
        self.assertFalse(R.compare(rec, R.environment({'TRIM_PI_KP': '.8', 'TRIM_PI_KI': '.8', 'TRIM_DEST_LAT_GAIN': '1.35'}))[0])

    def test_relative_store_name_reduced(self):
        rec = R.environment({'TRIM_RUNS': 'run-store-c'})
        self.assertEqual(rec['TRIM_RUNS'], {'path': 'TRIM_RUNS'})

    def test_nav3_switch_recorded(self):
        self.assertEqual(R.environment({'NAV3_DEST_REACQUIRE': '1'})['NAV3_DEST_REACQUIRE'], '1')

    def test_secret_redaction_is_case_insensitive(self):
        self.assertEqual(R.environment({'TRIM_api_key': 'x'})['TRIM_api_key'], '<redacted>')

    def test_missing_attribute_is_absent_not_skipped(self):
        class D: pass
        class N: pass
        eff = R.dest_effective(D(), N())
        self.assertEqual(eff['window'], R.ABSENT)
        self.assertEqual(eff['nav.DEST_WINDOW_BAND'], R.ABSENT)


class ContentDigest(unittest.TestCase):
    def test_same_variable_different_content_differs(self):
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as tmp:
            a = Path(tmp) / 'w1'; b = Path(tmp) / 'w2'
            a.mkdir(); b.mkdir()
            (a / 'policy.onnx').write_bytes(b'one'); (b / 'policy.onnx').write_bytes(b'two')
            ea = R.environment({'TRIM_MODELS': str(a)})
            eb = R.environment({'TRIM_MODELS': str(b)})
            self.assertNotEqual(ea['TRIM_MODELS']['sha256'], eb['TRIM_MODELS']['sha256'])
            self.assertFalse(R.compare(ea, eb)[0])
            ec = R.environment({'TRIM_MODELS': str(a)})
            self.assertEqual(R.compare(ea, ec), (True, []))
            self.assertEqual(R.environment({'TRIM_MODELS': str(Path(tmp) / 'none')})['TRIM_MODELS']['sha256'], 'missing')
