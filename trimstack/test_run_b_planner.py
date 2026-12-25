"""Run B planner adapter for slot_plan v18: calls, the two clocks (picture and end of the estimate), waist roll, refusals by name, the three pinned files.
The planner is replaced by a stand-in (no planner file, no model); the real one runs in the offline replay. Run: python -B -m trimstack.test_run_b_planner"""
import hashlib
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from . import run_b_flow as RBF
from . import run_b_planner as RBP

SLOTS = dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1000)
ENTRY = dict(lean=0.0)
TWO = dict(a_mm=2.0, b_mm_s=2.0, body_mm=((1e-9,) * 3,) * 2, lag_mm=(1e-9,) * 3)
STATE = dict(q_start=[0.1] * 8, posture={'waist_roll_joint': 0.004, 'left_knee_joint': 0.3}, pelvis_pos=[0, 0, 0.8], pelvis_quat=[1, 0, 0, 0])
def PO(t_estimate, roll=0.004, knee=0.3, est=1.0):
    """Joints of the picture that belongs to an estimate finished at t_estimate."""
    return dict(t=t_estimate - est, joints={'waist_roll_joint': roll, 'left_knee_joint': knee})


class Refusal(Exception):
    def __init__(self, rule, body_pair=None, value=None, limit=None, row=None, detail=''):
        super().__init__(rule); self.rule, self.body_pair, self.value, self.limit, self.row, self.detail = rule, body_pair, value, limit, row, detail


class Planner(types.SimpleNamespace):
    """Stand-in with the calls of v18. Times: 1.5 s to x = 0, 3.0 s to the stop after row 0, counted from the picture as in v18."""
    PathRefusal = Refusal

    def __init__(self): super().__init__(calls=[], fail=None, lean=0.004, turn=0.0, DRIFT=0., MEAS_ERR=0.)
    def Geometry(self, model, links): self.calls.append(('geo', links)); return 'geo'
    def path(self, lean=None): return dict(pelvis_pos=[.1, .2, .3], pelvis_quat=[1., 0, 0, 0], q=np.zeros((5, 8)), lean_rows=(self.lean if lean is None else lean) + self.turn * np.arange(5))

    def plan_nominal(self, geo, q, posture, pos, quat, W, row0_s, slot_s, picture_s, still_s, verbose=False, goals=None, grid=(), release_rule={}, entry=None):
        self.calls.append(('plan', q.tolist(), dict(posture), (row0_s, slot_s, picture_s, still_s), release_rule, entry))
        if self.fail: raise self.fail
        return dict(path=self.path(), planning_ticks=8000, wall_ms=12.5)

    def correct(self, path, base_shift, W, t_image, leg=1, q_now=None, posture=None, still_s=None, t_start=None, row0_s=None, slot_s=None, picture_s=None, release_rule={}):
        self.calls.append(('correct', leg, t_image, t_start, None if q_now is None else q_now.tolist(), posture, release_rule)); self.times = (row0_s, slot_s)
        if self.fail: raise self.fail
        if t_start - t_image < row0_s - 1e-6: raise Refusal('missing input', 't_start')          # as in v18: 2.0 s from the picture to row 0
        t = t_start - t_image
        return dict(path=self.path(None if q_now is None else q_now[8]), planning_ticks=1000, t_to_x0_s=t + 1.5 if leg == 1 else None, t_to_stop_s=t + 3., t_to_stop_end_s=t + 3. + (3.5 if leg == 1 else 1.),
                    margins_mm={k: 60. for k in RBF.MARGIN_KEYS}, picture_max_s=2.2 if leg == 1 else None, wall_ms=3.0, release=None)


def make(sp, **kw):
    return RBP.make_planner(None, ('right_hand_thumb_2_link',), **dict(dict(sp=sp, slots=SLOTS, entry=ENTRY, drift=TWO), **kw))


class PlannerAdapter(unittest.TestCase):
    def refused(self, rule, fn, *a, text='', **kw):
        with self.assertRaises(RBF.PathRefusal) as cm:
            fn(*a, **kw)
        self.assertEqual(cm.exception.rule, rule); self.assertIn(text, str(cm.exception))

    def test_calls(self):
        sp = Planner(); plan, corr = make(sp); p = plan(STATE, np.eye(4))
        self.assertEqual(sp.calls[0], ('geo', ['right_hand_thumb_2_link']))
        self.assertEqual(sp.calls[1], ('plan', [0.1] * 8 + [0.004], STATE['posture'], (2.0, 1.0, 1.5, 1.0), None, ENTRY))      # waist roll as measured, no release
        self.assertEqual((p['planning_ticks'], p['pelvis_pos'], p['wall_ms']), (8000, [.1, .2, .3], 12.5))
        corr(p, [0.] * 6, np.eye(4), 30.6, t_start=31.6, posture=PO(30.6, knee=.31))
        self.assertEqual(sp.calls[2][1::3], (1, None)); self.assertIsNone(sp.calls[2][6]); self.assertEqual(sp.calls[2][5], {'waist_roll_joint': .004, 'left_knee_joint': .31})      # leg 1: the joints of its picture too
        c = corr(p, [0.] * 6, np.eye(4), 30.6, leg=2, q_now=[.2] * 8 + [.0052], t_start=31.6, posture=PO(30.6, .0052, .32))
        self.assertEqual(sp.calls[3][4], [.2] * 8 + [.0052]); self.assertEqual(sp.calls[3][5], {'waist_roll_joint': .0052, 'left_knee_joint': .32})      # not those of the plan
        self.assertIsNone(c['t_to_x0_s']); self.assertIsNone(c['picture_max_s'])

    def test_the_two_clocks_count_the_drift_once(self):
        """Estimate finished at 30.6 s, picture at 29.6 s, row 0 at 31.6 s, stop at 34.6 s, end of the stop at 38.1 s."""
        sp = Planner(); plan, corr = make(sp); p = plan(STATE, np.eye(4)); c = corr(p, [0.] * 6, np.eye(4), 30.6, t_start=RBF.row0_time(30.6), posture=PO(30.6))
        self.assertAlmostEqual(sp.calls[-1][2], 29.6); self.assertAlmostEqual(sp.calls[-1][3], 31.6)
        for k, t in (('t_to_x0_s', 33.1), ('t_to_stop_s', 34.6), ('t_to_stop_end_s', 38.1)):
            self.assertAlmostEqual(30.6 + c[k], t, msg=k)
        self.assertEqual(c['picture_max_s'], 2.2)                                                  # counted from the stop: no conversion
        flow = RBF.RunBFlow(plan, corr, slots=SLOTS, drift=TWO)                                               # the flow's own rule: 8.5 s of drift from the picture on
        flow.t_picture, flow.t_image = 29.6, 30.6
        need = RBF.PART_OFFSET_MM + 2.0 * 8.5 + 2.0
        for d, ok in ((need + .01, True), (need - .01, False)):
            self.assertEqual(flow._drift_rule(dict(c, margins_mm={k: d for k in RBF.MARGIN_KEYS}), 1)[0], ok, d)

    def test_row_0_on_the_grid(self):
        sp = Planner(); plan, corr = make(sp); p = plan(STATE, np.eye(4))
        corr(p, [0.] * 6, np.eye(4), 30.601, t_start=31.601, posture=PO(30.601)); self.assertAlmostEqual(sp.calls[-1][3], 31.61, places=9)
        corr(p, [0.] * 6, np.eye(4), 30.6, t_start=31.60, posture=PO(30.6)); self.assertAlmostEqual(sp.calls[-1][3], 31.60, places=9)
        self.assertEqual(RBP.ceil_tick(31.6), RBP.ceil_tick(31.6 + 1e-12))
        self.refused('missing input', corr, p, [0.] * 6, np.eye(4), 30.6, posture=PO(30.6), text='t_start')

    def test_missing_inputs(self):
        sp = Planner()
        self.refused('missing input', RBP.make_planner, None, [], sp=sp, slots=SLOTS, entry=ENTRY, text='grasp_links')
        self.refused('missing input', make, sp, entry=None, text='library entry')
        plan, corr = make(sp)
        self.refused('missing input', corr, dict(path={}), [0.] * 6, np.eye(4), 30.6, t_start=31.6, text='was not called')
        self.refused('missing input', plan, dict(STATE, posture={}), np.eye(4), text='waist_roll')
        self.refused('missing input', plan, dict(STATE, q_start=[0.] * 9), np.eye(4), text='8 finite values')
        p = plan(STATE, np.eye(4))
        for q in (None, [0.] * 8, [0.] * 8 + [np.nan]):                                             # leg 2 needs the measured waist roll too
            self.refused('missing input', corr, p, [0.] * 6, np.eye(4), 30.6, leg=2, q_now=q, t_start=31.6, posture=PO(30.6), text='9 finite values')

    def test_drift_numbers_reach_the_planner(self):
        sp = Planner(); make(sp, drift=dict(TWO, a_mm=2.5, b_mm_s=3.5)); self.assertEqual((sp.MEAS_ERR, sp.DRIFT), (2.5, 3.5))
        with self.assertRaisesRegex(ValueError, 'are needed, no default'): make(sp, drift=None)
        del sp.DRIFT; self.refused('planner not released', make, sp, text='no DRIFT and MEAS_ERR')

    def test_joints_older_than_the_picture(self):
        """The second guard, in the adapter itself: joints from before the picture, missing, or not the ones of the plan. Nothing reaches the planner."""
        sp = Planner(); plan, corr = make(sp); p = plan(STATE, np.eye(4)); n = len(sp.calls)
        for leg, q in ((1, None), (2, [.2] * 8 + [.004])):
            call = lambda posture, rule, text: self.refused(rule, corr, p, [0.] * 6, np.eye(4), 30.6, leg=leg, q_now=q, t_start=31.6, posture=posture, text=text)
            call(dict(PO(30.6), t=29.599), 'old posture', 'joints of 29.599 s for the picture of 29.600 s'); call(dict(PO(30.6), t=np.nan), 'old posture', 'joints of nan'); call(dict(STATE['posture']), 'missing input', 'posture: dict(t, joints)')
            call(None, 'missing input', 'posture: dict(t, joints)'); call(dict(t=29.6), 'missing input', 'posture: dict(t, joints)')
            call(dict(t=29.6, joints={'waist_roll_joint': .004}), 'missing input', 'left_knee_joint'); call(dict(t=29.6, joints={'waist_roll_joint': .004, 'left_knee_joint': np.nan}), 'missing input', '2 finite joints')
        self.refused('old posture', corr, p, [0.] * 6, np.eye(4), 30.6, leg=2, q_now=[.2] * 8 + [.0052], t_start=31.6, posture=PO(30.6), text='waist roll 0.005200 rad in q_now, 0.004000 rad')
        self.assertEqual(len(sp.calls), n); self.assertTrue({'missing input', 'old posture'} <= set(RBF.ERROR_RULES))                      # an error of the program, not a reason for one more picture

    def test_waist_roll_does_not_move(self):
        """Eight joints are driven. A path that needs the ninth one is refused, in the plan and in the correction."""
        sp = Planner(); sp.turn = 1e-5; plan, corr = make(sp); self.refused('waist roll not wired', plan, STATE, np.eye(4))
        sp.turn = 0.; p = plan(STATE, np.eye(4))
        for turn, lean in ((1e-5, .004), (0., .005), (np.nan, .004)):
            sp.turn, sp.lean = turn, lean
            self.refused('waist roll not wired', corr, p, [0.] * 6, np.eye(4), 30.6, t_start=31.6, posture=PO(30.6))

    def test_refusal_keeps_name_and_values(self):
        sp = Planner(); plan, corr = make(sp); p = plan(STATE, np.eye(4)); sp.fail = Refusal('part_wall', ('part', 'wall'), 8.123, 10., 44)
        for fn, a, kw in ((plan, (STATE, np.eye(4)), {}), (corr, (p, [0.] * 6, np.eye(4), 30.6), dict(t_start=31.6, posture=PO(30.6)))):
            self.refused('part_wall', fn, *a, text="('part', 'wall'), value 8.12, limit 10.00, row 44", **kw)

    def test_three_pinned_files(self):
        text = dict(slot_release=b"NAME = 'R'\n", slot_plan=b"from . import slot_release as SR\nNAME = 'P' + SR.NAME\n", slot_library=b"from . import slot_plan as SP\nNAME = 'L' + SP.NAME\n")
        with tempfile.TemporaryDirectory() as d:
            for n, b in text.items():
                (Path(d) / (n + '.py')).write_bytes(b)
            self.refused('planner not released', RBP._load_sp, d, text='is not the pinned')
            pin = tuple((n, hashlib.sha256(b).hexdigest()) for n, b in text.items()); before = {k: v for k, v in sys.modules.items() if 'slot_' in k}
            with mock.patch.object(RBP, 'PINNED', pin):
                sp = RBP._load_sp(d)
                self.assertEqual((sp.NAME, sp.slot_library.NAME), ('PR', 'LPR'))                    # each found the checked one, not a file of the package
                self.assertEqual({k: v for k, v in sys.modules.items() if 'slot_' in k}, before)
                for n in text:                                                                       # one foreign file: nothing runs
                    f = Path(d) / (n + '.py'); f.write_bytes(b"raise RuntimeError('executed')\n"); self.refused('planner not released', RBP._load_sp, d, text=n + '.py: sha256')
                    f.unlink(); self.refused('planner not released', RBP._load_sp, d, text=n + '.py is missing'); f.write_bytes(text[n])
        self.assertEqual([n for n, _ in RBP.PINNED], ['slot_release', 'slot_plan', 'slot_library']); self.assertEqual({len(h) for _, h in RBP.PINNED}, {64})

    def test_library_entry(self):
        with tempfile.TemporaryDirectory() as d:
            slots = dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1500, CORRECT_LEG2_TICKS=1000); times = dict(row0_s=2.5, slot_leg2_s=1., picture_s=1.5, still_s=1.); f = str(Path(d) / 'e.npz'); np.savez(f, lean=0.0, **times); h = hashlib.sha256(Path(f).read_bytes()).hexdigest()
            sp = types.SimpleNamespace(slot_library=types.SimpleNamespace(load=lambda z: dict(lean=float(z['lean']))))
            self.assertEqual(RBP.load_entry(sp, f, h, slots), dict(lean=0.0))
            for bad in (None, '', '0' * 64):
                self.refused('library entry', RBP.load_entry, sp, f, bad, slots)
            def entry(run, text=None, **file):                                                  # the times of the file against those of the run, in both directions; None: not in the file
                np.savez(f, lean=0.0, **{k: v for k, v in file.items() if v is not None}); h = hashlib.sha256(Path(f).read_bytes()).hexdigest()
                self.assertEqual(RBP.load_entry(sp, f, h, run), dict(lean=0.0)) if text is None else self.refused('library entry', RBP.load_entry, sp, f, h, run, text=text)
            same = dict(slots, CORRECT_TICKS=1000)
            entry(same, 'row0_s: file 2.500 s, run 2.000 s', **times); entry(slots, 'row0_s: file 2.000 s, run 2.500 s', **dict(times, row0_s=2.)); entry(slots, 'slot_leg2_s: file 1.500 s, run 1.000 s', **dict(times, slot_leg2_s=1.5)); entry(dict(slots, CORRECT_LEG2_TICKS=900), 'slot_leg2_s: file 1.000 s, run 0.900 s', **times)
            entry(slots, 'picture_s: file 1.400 s, run 1.500 s', **dict(times, picture_s=1.4)); entry(slots, 'still_s: file 2.000 s, run 1.000 s', **dict(times, still_s=2.)); entry(slots, 'row0_s: file nan s', **dict(times, row0_s=np.nan))
            for k in ('row0_s', 'picture_s', 'still_s'): entry(slots, k + ': file does not name it', **dict(times, **{k: None}))
            old = dict(row0_s=2., picture_s=1.5); entry(same, **old); entry(same, **dict(old, still_s=1.)); entry(same, 'still_s: file 2.000 s', **dict(old, still_s=2.))      # files up to f1: one time for both legs, still_s not always named
            entry(slots, 'slot_leg2_s: file 1.500 s (one time for both legs), run 1.000 s', **dict(old, row0_s=2.5)); entry(same, 'row0_s: file does not name it', picture_s=1.5)
            np.savez(f, lean=0.05, **times); h = hashlib.sha256(Path(f).read_bytes()).hexdigest()
            self.refused('waist roll not wired', RBP.load_entry, sp, f, h, slots, text='0.050 rad')


class SlotOfEachLeg(unittest.TestCase):
    def test_times_that_the_planner_gets(self):
        """Estimate 1.0 s, correction 2.0 s in leg 1 and 1.0 s in leg 2. The nominal path is planned with the longer time, the standstill at the stop and the longest wait there with that of leg 2."""
        sp = Planner(); plan, corr = make(sp, slots=dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=2000, CORRECT_LEG2_TICKS=1000)); p = plan(STATE, np.eye(4)); self.assertEqual(next(c for c in sp.calls if c[0] == 'plan')[3][:2], (3., 2.))
        r = corr(p, [0.] * 6, np.eye(4), 30.6, t_start=32.6, posture=PO(30.6)); self.assertEqual((sp.times, r['planning_ticks']), ((2., 1.), 2000)); self.assertAlmostEqual(sp.calls[-1][3] - sp.calls[-1][2], 3., places=9)      # from the picture to row 0
        r = corr(p, [0.] * 6, np.eye(4), 40.6, leg=2, q_now=[.2] * 8 + [.0052], t_start=41.6, posture=PO(40.6, .0052)); self.assertEqual((sp.times, r['planning_ticks']), ((2., 1.), 1000)); self.assertAlmostEqual(sp.calls[-1][3] - sp.calls[-1][2], 2., places=9)
        with self.assertRaisesRegex(RBF.PathRefusal, 't_start: 1.000 s after the estimate, the slot of leg 1 is 2.000 s'): corr(p, [0.] * 6, np.eye(4), 30.6, t_start=31.6, posture=PO(30.6))
        with self.assertRaisesRegex(RBF.PathRefusal, 'may not have more time'): make(Planner(), slots=dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1000, CORRECT_LEG2_TICKS=1001))


if __name__ == '__main__':
    unittest.main()
