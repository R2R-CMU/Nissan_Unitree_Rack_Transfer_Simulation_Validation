"""The real wrist fit in the complete flow of run B, on rendered pictures of the waiting point and of the 0.20 m stop (offline replay, no simulation step; about 3 minutes per replay).
Needs TRIM_RUN_B_PICTURES_RUN (recorded walk with stand, read only) and TRIM_RUN_B_START_ENV (settings of a start of run B, NUL separated: files of stage 1, entry, template). Run: python -B -m trimstack.test_run_b_pictures"""
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

from .run_b_pictures import pose_error
from .run_b_replay import as_started
from .test_shared_design import shared_design

HERE = Path(__file__).resolve().parent
RUN, SETTINGS = os.environ.get('TRIM_RUN_B_PICTURES_RUN'), os.environ.get('TRIM_RUN_B_START_ENV')
MAX_MM, MAX_DEG = 2.5, 0.5             # the fit has a known constant error of about 1.8 mm; a larger one is a new fault


class Error(unittest.TestCase):
    def test_pose_error(self):
        A = np.eye(4); B = np.eye(4); B[:3, 3] = [.003, 0, .004]; self.assertAlmostEqual(pose_error(B, A)[0], 5.); self.assertEqual(pose_error(A, A), (0., 0.))
        c, s = np.cos(np.radians(2.)), np.sin(np.radians(2.)); B = np.eye(4); B[:2, :2] = [[c, -s], [s, c]]; self.assertAlmostEqual(pose_error(B, A)[1], 2., 6)


class Options(unittest.TestCase):
    def test_one_of_the_two_sources_and_no_more(self):
        base = [sys.executable, '-B', '-m', 'trimstack.run_b_replay', 'run', '/nowhere/out.json', '--turn=-1,0,0;0,0,0;3,6;0', '--turn-source=x', '--late-picture=off', '--slots-s=1.0,1.0,6.0', '--template', 'a', '--stage1', 'b', '--entry', 'c', '--odometry', '0', '0', '--picture-after', '1', '--stop-picture-after', '.5', '--drift-a', '2', '--drift-b', '2', '--body-motion', '1,1,1;1,1,1', '--arm-lag', '.5,.1,.8']
        for more, text in (([], 'one of the arguments --later-W --render --recorded is required'), (['--later-W', 'd', '--render', '1'], 'not allowed with'), (['--later-W', 'd', '--without-part'], 'need --render'), (['--recorded', '--render', '1'], 'not allowed with'), (['--later-W', 'd', '--leg1-as-run'], 'need --recorded'), (['--render', '1', '--old-joints', '2'], 'need --recorded'), (['--recorded', '--old-joints', '3'], 'invalid choice'), (['--later-W', 'd', '--slip', '1', '0', '0', '0', '0', '0'], 'need --render')):
            with self.subTest(more): r = subprocess.run(base + more, capture_output=True, text=True, cwd=str(HERE.parent)); self.assertEqual(r.returncode, 2, r.stderr); self.assertIn(text, r.stderr)


@unittest.skipUnless(RUN and SETTINGS, 'needs TRIM_RUN_B_PICTURES_RUN and TRIM_RUN_B_START_ENV')
class Flow(unittest.TestCase):
    """Skipped without the two settings, and skipped is not passed: whoever puts this module into a list of tests before a start sets both."""
    @classmethod
    def setUpClass(cls): cls.folder, cls.design = tempfile.mkdtemp(prefix='run_b_pictures_', dir=os.environ.get('TMPDIR')), shared_design(RUN)      # results of all replays, about 5 MB each, stay

    def replay(self, *more):
        rc, o, _, text = as_started(RUN, SETTINGS, self.folder, self.design, *more, stand_only=True)      # a dry run up to the stand; the settings of run B are those of another start
        self.assertIsNotNone(o, text[-2500:]); self.assertIn('another start', o['summary']['settings_of']); return rc, o['reason'], o['summary']

    def accepted(self, s, slip):
        self.assertEqual(s['state'], 'done'); self.assertEqual(s['errors'], []); p = s['rendered']; self.assertLess(abs(p['check']['median_mm']), .1); self.assertEqual([x['picture'] for x in p['errors']], ['first', 'later', 'later']); self.assertEqual(p['slip'], slip)
        for x in p['errors']: self.assertNotIn('refused', x); self.assertLess(x['mm'], MAX_MM); self.assertLess(x['deg'], MAX_DEG)

    def plain(self):
        """The replay without a planted fault, once for all tests."""
        if not hasattr(type(self), 'without_fault'): type(self).without_fault = self.replay('--render', '90037')
        return self.without_fault

    def test_to_the_end_with_the_real_fit(self):
        rc, why, s = self.plain(); self.assertEqual(rc, 0, why); self.accepted(s, [0.] * 6)

    def test_a_slip_in_the_hand_is_followed(self):
        """1.4 mm and 0.6 degrees after the first picture. The error against the slipped pose alone would not show a fit that ignores the slip (1.83 mm, limit 2.5: slip and the known error of the fit
        largely hide each other), so each later estimate is compared with the one without slip and the same noise: it must have moved by the planted slip.
        The slip goes away from the fingers. The other way it pushes the part into fingers that stand still in this replay, and the planner refuses by its rule: grasp_contact -3.02 to -3.05 mm,
        limit -3.00 (2.95 to 2.98 mm with the finger angles of the plan, as up to r2). Without slip 1.8 mm."""
        slip = [-.8, 0., 1.2, 0., -.6, 0.]; rc, why, s = self.replay('--render', '90037', '--slip', *map(str, slip)); self.assertEqual(rc, 0, why); self.accepted(s, slip)
        a, b = ([np.array(e['W']) for e in x['estimates']] for x in (self.plain()[2], s)); self.assertEqual((len(a), len(b)), (2, 2))
        for u, v in zip(a, b):
            R = v[:3, :3] @ u[:3, :3].T; turn = np.degrees(.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])); mm = 1e3 * (v[:3, 3] - u[:3, 3]); print('estimate moved by', mm.round(2), 'mm,', turn.round(2), 'deg')
            self.assertLess(np.linalg.norm(mm - slip[:3]), .3); self.assertLess(np.linalg.norm(turn - slip[3:]), .1)

    def test_part_gone_is_refused(self):
        """Planted fault: no part in the hand from the second picture on. No later picture may be accepted, and the arm does not go into the slot."""
        rc, why, s = self.replay('--render', '90038', '--without-part'); self.assertEqual(rc, 1); self.assertNotEqual(s['state'], 'done'); later = [x for x in s['rendered']['errors'] if x['picture'] == 'later']
        self.assertEqual(s['errors'], []); self.assertEqual(len(later), 2); self.assertTrue(all('weak CAD match' in x.get('refused', '') for x in later), later); self.assertNotIn('entry', [e[1] for e in s['events']])


if __name__ == '__main__':
    unittest.main()
