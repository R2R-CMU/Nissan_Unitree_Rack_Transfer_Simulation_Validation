"""Regression checks for video discovery, deduplication and publication."""
from contextlib import redirect_stdout
import hashlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from sim_kitting.release import mirror_recordings as mirror


class RecordingMirrorTest(unittest.TestCase):
    def test_only_team_movies_are_selected(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            included = [
                'work/sim_kitting/media/film.mp4',
                'work/sim_kitting/fullstack/results/run/film-grip.mp4',
                'work/.operator-runs/test-run/film-eye.mp4',
                'work/sim_kitting/locomotion/results/test-run/walk.mp4',
                'work/deliverables/Nissan Simulation/assembly.mp4',
                'state/whole-body/run/film.mp4',
                'temp/r2r-blender/compact/proof.mp4',
                'temp/r2r-hatch-presentation/film-eye.mp4',
                'temp/nissan_d08_wide.mp4',
            ]
            excluded = [
                'temp/personal.mov',
                'temp/nissan_d08_unrelated.mp4',
                'temp/r2r-sim-reference/v2d.mp4',
                'temp/r2r-upstream-ui.year/video/ego.mp4',
                'temp/r2r-blender/reference/movie.mp4',
                'work/sim_kitting/fullstack/results/vendor/model.mp4',
                'work/other-project/demo.mp4',
                'work/output/unrelated.mp4',
                'work/.cache/other-project/movie.mp4',
                'temp/r2r-hatch-presentation/unrelated.mp4',
            ]
            for name in included + excluded:
                path = root / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(b'camera data')
            (root/'work/sim_kitting/media/link.mp4').symlink_to(root/'temp/personal.mov')
            files = list(mirror.discover(root/'work',root/'state',[root/'temp']))
            self.assertEqual({str(p.relative_to(root)) for _,p in files},set(included))
            rows = mirror.capture(root/'cache',files)
            self.assertEqual(len(rows),len(included))
            self.assertEqual(len(list((root/'cache/objects').iterdir())),1)
            self.assertEqual({row['sha256'] for row in rows},{hashlib.sha256(b'camera data').hexdigest()})

    def test_manifest_retains_previous_paths_and_rejects_bad_objects(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            with patch.object(mirror, 'STATION_ROOT',root):
                (root/'objects').mkdir()
                data = b'full video'
                sha = hashlib.sha256(data).hexdigest()
                rows = [dict(path=f'workspace/{name}',bytes=len(data),sha256=sha,mtime=1.0)
                        for name in ['source.mp4','copy.mp4']]
                def publish(records):
                    output = io.StringIO()
                    with patch('sys.stdin',io.StringIO(mirror.encode(records).decode())), redirect_stdout(output):
                        mirror.station_session('publish')
                    return json.loads(output.getvalue())
                with self.assertRaises(RuntimeError):
                    publish(rows)
                (root/'objects'/sha).write_bytes(b'bad')
                with self.assertRaises(ValueError):
                    publish(rows)
                self.assertFalse((root/'mac.jsonl').exists())
                (root/'objects'/sha).write_bytes(data)
                first = publish(rows)
                self.assertEqual(first['paths'],2)
                self.assertEqual(first['unique_objects'],1)
                self.assertEqual(publish(rows[:1]),first)
                self.assertEqual(mirror.hash_file(root/'mac.jsonl'),first['manifest_sha256'])


if __name__=='__main__':
    unittest.main()
