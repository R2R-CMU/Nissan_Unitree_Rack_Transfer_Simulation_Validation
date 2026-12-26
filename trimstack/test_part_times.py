"""Times of hand fit, correction and rack check, each for itself (TRIM_RUN_B_PART_TIMES, only for the log). No simulation step. Needs TRIM_ROOT.
Run: python -B -m trimstack.test_part_times"""
import os
import time
import unittest
from unittest import mock

import numpy as np

from . import run_b_live as RL, test_run_b_live as TL
from .test_run_b_live import Rig


@unittest.skipIf(TL.MODEL is None, 'TRIM_ROOT unset')
class PartTimes(TL.Case):
    RULE, slots = TL.LatePicture.RULE, TL.LatePicture.slots

    def alike(self, a, b):
        self.assertEqual((len(a.out), a.states, a.c.reason, len(a.live.jobs)), (len(b.out), b.states, b.c.reason, len(b.live.jobs)))
        for x, y in zip(a.out, b.out):
            for i in (1, 2, 4): self.assertTrue(x[i] is None and y[i] is None or np.array_equal(x[i], y[i]), (x[0], i))

    def test_times_of_the_parts_change_nothing(self):
        """Hand fit, correction and rack check, each with its own start and end on the clock of the computer, nice value and load; a refused correction is timed, too. Torques, targets, states and jobs as without the switch; without it no list and no line."""
        check = lambda leg, picture, W, result: time.sleep(.01) or dict(rule=0, text='', reduced_mm=dict(result['margins_mm']), fit=None)
        def play(times, refuse=False, **kw):
            with self.slots():
                r = Rig(picture=self.RULE, **kw); r.live.p.update(rack_check=check, part_times=times); r.live.rack_refuses = refuse; r.said = []; r.live.log = r.said.append; r.run()
            r.record = r.live.summary(); return r
        for refuse in (False, True):
            with self.subTest(refuse=refuse):
                off, now = play(False, refuse), time.time(); on = play(True, refuse); self.alike(off, on); self.assertNotIn('part_times', off.record); self.assertFalse([x for x in off.said if 'time of' in x]); T = on.record['part_times']
                self.assertEqual([(x['part'], x['leg']) for x in T], [('hand fit', 'first picture'), ('hand fit', 'late picture'), ('hand fit', 1), ('correction', 1), ('rack check', 1), ('hand fit', 2), ('correction', 2), ('rack check', 2)])
                for x in T: self.assertTrue(now <= x['start'] <= x['end'] <= time.time() and x['nice'] == os.nice(0) and x['load'] > 0.)
                self.assertTrue(all(b['start'] >= a['end'] for a, b in zip(T, T[1:]))); self.assertGreater(T[4]['end'] - T[4]['start'], .0099); self.assertEqual(len([x for x in on.said if 'run B: time of ' in x]), 8)
        self.assertEqual([x['leg'] for x in play(True, True, change=dict(correct1=[TL.RBF.PathRefusal('part_wall', 'planted'), {}])).record['part_times'] if x['part'] == 'correction'], [1, 1, 2])

        def fails(*a): raise OSError('planted')
        off = play(False)
        with mock.patch.object(RL, 'or_none', lambda fn: None): on = play(True)
        self.alike(off, on); self.assertEqual([(x['nice'], x['load']) for x in on.record['part_times']], [(None, None)] * 8); self.assertEqual(len([x for x in on.said if 'nice None, load None' in x]), 8); self.assertIsNone(RL.or_none(fails))      # not given by the system: written down as missing, the calculation goes on

    def test_switch_of_the_times(self):
        self.assertEqual([RL.part_times_rule(e) for e in ({}, {RL.PART_TIMES: ''}, {RL.PART_TIMES: '0'}, {RL.PART_TIMES: '1'})], [False, False, False, True])
        with self.assertRaisesRegex(ValueError, 'TRIM_RUN_B_PART_TIMES must be 1'): RL.part_times_rule({RL.PART_TIMES: 'yes'})


if __name__ == '__main__':
    unittest.main()
