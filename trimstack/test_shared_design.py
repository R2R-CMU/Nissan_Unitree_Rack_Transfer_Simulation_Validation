"""One geometry folder of the policy for all tests that play a recorded run: made once, read-only, checked at every start. Needs TRIM_RUN_B_RECORD for its own test.
Run: python -B -m trimstack.test_shared_design"""
import hashlib
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

RECORD = os.environ.get('TRIM_RUN_B_RECORD')


def files_sha(folder):
    """{path in the folder: sha256} of all files."""
    return {str(f.relative_to(folder)): hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(Path(folder).rglob('*')) if f.is_file()}


def shared_design(run, place=None):
    """The geometry folder of the policy (53 MB) for this run, made ONCE in place (TRIM_RUN_B_DESIGNS, a folder that stays; without it a new one per suite), files read-only. At every start all its files are
    compared with the list of hashes beside it, and with what design_tree would make for this run today. A difference is an error: nothing is repaired or overwritten."""
    from . import sensor_contract as SC
    place = Path(place or os.environ.get('TRIM_RUN_B_DESIGNS') or tempfile.mkdtemp(prefix='run_b_design_', dir=os.environ.get('TMPDIR'))); design, listed, root = place / 'design', place / 'design.sha256.json', Path(run) / 'wrist_root'
    if not design.exists():
        SC.design_tree(root, design, all_racks=True)
        for f in design.rglob('*'):
            if f.is_file(): f.chmod(0o444)
        with open(listed, 'x') as g: json.dump(files_sha(design), g, indent=0)
    have = files_sha(design); want = json.loads(listed.read_text())
    if have != want:
        raise ValueError('%s is not as it was made: %s' % (design, sorted(k for k in set(have) | set(want) if have.get(k) != want.get(k))[:5]))
    copied = {}
    with tempfile.TemporaryDirectory() as d, mock.patch.object(SC.shutil, 'copyfile', lambda a, b: copied.__setitem__(str(Path(b).relative_to(Path(d) / 'x')), hashlib.sha256(Path(a).read_bytes()).hexdigest())):
        SC.design_tree(root, Path(d) / 'x', all_racks=True); now = dict(files_sha(Path(d) / 'x'), **copied)      # the small files are written, of the copies only the hash is taken
    if have != now:
        raise ValueError('%s is not the geometry of %s: %s' % (design, Path(run).name, sorted(k for k in set(have) | set(now) if have.get(k) != now.get(k))[:5]))
    return design


@unittest.skipUnless(RECORD, 'needs TRIM_RUN_B_RECORD')
class SharedDesign(unittest.TestCase):
    def test_made_once_checked_every_time(self):
        """A small made-up run folder: the second call makes nothing new; a changed, a missing and an additional file and another run are found."""
        root = Path(RECORD) / 'wrist_root'
        with tempfile.TemporaryDirectory() as d:
            small = Path(d) / 'run' / 'wrist_root'; small.mkdir(parents=True); scene = json.loads((root / 'scene.json').read_text()); scene['parts'] = scene['parts'][:1]; scene['parts'][0].update(visual='parts/a.stl', collision=['parts/b.stl'])
            (small / 'parts').mkdir(); (small / 'parts/a.stl').write_bytes(b'a'); (small / 'parts/b.stl').write_bytes(b'b'); (small / 'scene.json').write_text(json.dumps(scene)); (small / 'reach.json').write_bytes((root / 'reach.json').read_bytes()); (small / 'approach.xml').write_text('<mujoco/>')
            place = Path(d) / 'shared'; design = shared_design(small.parent, place); made = {f: f.stat().st_mtime_ns for f in design.rglob('*')}; self.assertEqual(sorted(files_sha(design)), ['approach.xml', 'parts/a.stl', 'parts/b.stl', 'reach.json', 'scene.json'])
            self.assertEqual(shared_design(small.parent, place), design); self.assertEqual({f: f.stat().st_mtime_ns for f in design.rglob('*')}, made); self.assertTrue(all(not f.stat().st_mode & 0o222 for f in made if f.is_file()))
            (small / 'parts/b.stl').write_bytes(b'c')
            with self.assertRaisesRegex(ValueError, "is not the geometry of run: .'parts/b.stl'"): shared_design(small.parent, place)
            (small / 'parts/b.stl').write_bytes(b'b'); (design / 'more').write_bytes(b'x')
            with self.assertRaisesRegex(ValueError, "not as it was made: .'more'"): shared_design(small.parent, place)
            (design / 'more').unlink(); (design / 'parts/a.stl').chmod(0o644); (design / 'parts/a.stl').write_bytes(b'x')
            with self.assertRaisesRegex(ValueError, "not as it was made: .'parts/a.stl'"): shared_design(small.parent, place)


if __name__ == '__main__':
    unittest.main()
