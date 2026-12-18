"""Unit tests of the evaluator-only placement score (no physics). Run: python -B -m unittest trimstack.test_place_eval"""
import json, os, subprocess, sys, unittest
from pathlib import Path
import numpy as np
from trimstack import place_eval as pe

ROOT = os.environ.get('TRIM_ROOT', '/home/r2r/nissan_workcell_2026-12-13')
# A box with part1's bounding size, axes as in the Amendment 10 pose after roll 90 deg: x 0.452, y 0.081, z 0.170.
BOX = np.array([[x, y, z] for x in (0., .452) for y in (-.0405, .0405) for z in (-.085, .085)])   # body frame
ROLL90 = np.array(pe.NOMINAL_QUAT)


def slots():
    return json.loads(Path(ROOT, 'scene.json').read_text())['racks'][1]['slots']


def pose_in(slot, x=.006, y=None, z=None):
    """Body origin so that the box (rolled 90 deg about x: body y -> world z, body z -> world -y) sits in slot."""
    yc = slot['pos'][1] if y is None else y
    return np.r_[x, yc, slot['floor_m'] + (.0405 if z is None else z), ROLL90]


class PlaceEval(unittest.TestCase):
    def setUp(self):
        self.slots = slots()
        self.D01 = self.slots[0]

    def hist(self, pose, moving_mm=0.):
        t = np.linspace(0., .6, 61)
        P = np.repeat(pose[None], len(t), 0)
        P[:, 0] += np.linspace(0., moving_mm/1e3, len(t))
        return t, P

    def test_oversized_box_not_inside(self):
        s = self.D01
        out = pe.score(BOX, *self.hist(pose_in(s)), s, self.slots)   # rolled box spans 170 mm > 135 mm opening
        self.assertFalse(out['inside'] or out['placed'])
        self.assertIn('inside', out['failed'])

    def test_overhang_wrong_slot_moving_touching(self):
        s = self.D01
        thin = BOX * [1., 1., .4]                 # 68 mm tall section: fits and leaves partner room
        ok = pose_in(s, y=s['pos'][1] - s['size'][1]/2 + .034)
        self.assertTrue(pe.score(thin, *self.hist(ok), s, self.slots)['placed'])
        over = ok.copy(); over[0] = -.010
        r = pe.score(thin, *self.hist(over), s, self.slots)
        self.assertFalse(r['no_overhang'] or r['placed'])
        r = pe.score(thin, *self.hist(ok, moving_mm=3.), s, self.slots)
        self.assertFalse(r['stable'] or r['placed'])
        r = pe.score(thin, *self.hist(ok), s, self.slots, robot_touching=True)
        self.assertEqual(r['failed'], ['released'])
        other = pose_in(self.slots[1], y=self.slots[1]['pos'][1] - .0675 + .034)
        r = pe.score(thin, *self.hist(other), s, self.slots)
        self.assertEqual((r['settled_in'], r['correct_opening'], r['placed']), ('D02', False, False))
        r = pe.score(thin, *self.hist(ok), s, self.slots, warnings=2)
        self.assertIn('warnings', r['failed'])

    def test_short_history_refused(self):
        with self.assertRaises(ValueError):
            pe.score(BOX, [0., .2], [pose_in(self.D01)]*2, self.D01)

    def test_policy_never_imports_place_eval(self):
        code = ('import sys, trimstack.policy; '
                'bad=[m for m in sys.modules if m.endswith("place_eval") or m.endswith("carry_eval")]; '
                'print(bad); sys.exit(1 if bad else 0)')
        r = subprocess.run([sys.executable, '-B', '-c', code], cwd=Path(__file__).resolve().parents[1],
                           capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)


if __name__ == '__main__':
    unittest.main()
