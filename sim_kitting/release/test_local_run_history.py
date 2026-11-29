"""The history backup must include open runs and their uncheckpointed events."""
from contextlib import closing
import gzip
from pathlib import Path
import sqlite3
import tempfile
import unittest

from sim_kitting.release.sync_local_runs import local_database, trials
from sim_kitting.release import sync_station_logs as archive


class StationEvidenceTest(unittest.TestCase):
    def test_restored_simulation_logs_are_collected(self):
        folder = Path('deployment/sim_kitting/fullstack/results/study')
        for filename in ('checkpoint.log', 'triangle_checkpoint.py', 'scored-checkpoint.jpg'):
            path = folder / filename
            self.assertEqual(archive.category(path, path.parts), 'measurements')
        for filename in ('model_checkpoint.npz', 'model-checkpoint.json'):
            path = folder / filename
            self.assertIsNone(archive.category(path, path.parts))

    def test_compressed_sensor_table_can_be_read_after_restore(self):
        path = Path('deployment/sim_kitting/fullstack/results/study/frames.csv.gz')
        plain = b'frame,visible_rack_tags\n0,2\n'
        content = gzip.compress(plain)
        row = {'path': str(path), 'class': archive.category(path, path.parts)}
        self.assertEqual(row['class'], 'measurements')
        archive.validate_capture(path, content)
        self.assertTrue(archive.want_readable(row))
        with tempfile.TemporaryDirectory() as temp:
            archive.write_readable(Path(temp), row, content)
            self.assertEqual((Path(temp) / (str(path) + '.txt')).read_bytes(), plain)


class OperatorHistoryTest(unittest.TestCase):
    def test_temporary_station_with_open_wal(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            trial = root / 'r2r-bench-grip'
            trial.mkdir()
            history = trial / 'history.sqlite3'
            work = root / 'snapshot'
            work.mkdir()
            with closing(sqlite3.connect(history)) as operator:
                operator.execute('pragma journal_mode=wal')
                operator.execute('pragma wal_autocheckpoint=0')
                operator.execute('create table runs(id, started, ended, part, job, status, seconds, snapshot)')
                operator.execute('create table events(id, timestamp, run_id, kind, message)')
                operator.execute("insert into runs(id, status) values('D08', 'running')")
                operator.execute("insert into events(run_id, message) values('D08', 'start')")
                operator.commit()
                self.assertGreater(Path(str(history) + '-wal').stat().st_size, 0)
                self.assertIn(history, list(trials(root)))
                data = local_database(history, work, operator_history=True)
            saved = root / 'restored.sqlite3'
            saved.write_bytes(data)
            with closing(sqlite3.connect(saved)) as restored:
                self.assertEqual(restored.execute('select id, status from runs').fetchall(), [('D08', 'running')])
                self.assertEqual(restored.execute('select message from events').fetchall(), [('start',)])

    def test_unrelated_history_does_not_match_operator_schema(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            other = root / 'history.sqlite3'
            with closing(sqlite3.connect(other)) as session:
                session.execute('create table unrelated(id)')
                session.commit()
            with self.assertRaisesRegex(ValueError, 'operator history schema'):
                local_database(other, root, operator_history=True)
