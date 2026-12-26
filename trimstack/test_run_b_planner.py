"""Run B planner adapter for slot_plan v18: calls, the two clocks (picture and end of the estimate), waist roll, refusals by name, the three pinned files.
The planner is replaced by a stand-in (no planner file, no model); the real one runs in the offline replay. Run: python -B -m trimstack.test_run_b_planner"""
import hashlib
import json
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

    def __init__(self): super().__init__(calls=[], fail=None, lean=0.004, turn=0.0, DRIFT=0., MEAS_ERR=0., A_LIM=.80, KNOT_S=.05, ROW_S=.01)
    def Geometry(self, model, links): self.calls.append(('geo', links)); return 'geo'
    def path(self, lean=None): return dict(pelvis_pos=[.1, .2, .3], pelvis_quat=[1., 0, 0, 0], q=np.zeros((5, 8)), t=np.arange(5) * .01, stop_row=2, go_row=2, lean_rows=(self.lean if lean is None else lean) + self.turn * np.arange(5))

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


def moved(seconds, way=1.):
    """Rows of one joint that goes this way in this time, from rest to rest."""
    x = np.linspace(0., 1., int(round(seconds * 100)) + 1); q = np.zeros((len(x), 8)); q[:, 3] = way * (10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5); return q


def content(x):
    """Everything in a path or in settings as bytes, in its order; other objects by their identity."""
    if isinstance(x, dict): return [(str(k), content(v)) for k, v in x.items()]
    if isinstance(x, (list, tuple)): return [content(v) for v in x]
    if isinstance(x, type): return id(x), sorted((k, repr(v)) for k, v in vars(x).items())
    return (x.shape, str(x.dtype), x.tobytes()) if isinstance(x, np.ndarray) else repr(x)


class Legs(Planner):
    """Stand-in whose corrected leg lasts as long as `first` says, and for a path with a longer start time as long as that asks for (ceil on the grid, as the planner) - or what `answers` says for each time in turn: seconds, or a refusal."""
    class Settings: use, accept, rounds = .92, .98, 10

    def __init__(self, planned=(3.3, 3.1), acc=(.70, .767), first=(3.3, 3.1), answers=(), need=.95, takes=.1):
        super().__init__(); self.share, self.takes, self.clock = need, takes, 0.; self.planned = planned; one = [np.abs(RBP.AH.row_acceleration(np.vstack([np.zeros((50, 8)), moved(s), moved(1.)[[-1] * 50]]))).max() for s in planned]; ways = [a / x for a, x in zip(acc, one)]
        a, b = moved(planned[0], ways[0]), moved(planned[1], ways[1]); self.nominal = np.vstack([a, np.tile(a[-1], (50, 1)), a[-1] + b[1:]]); self.first, self.answers, self.asked, self.aims = first, list(answers), [], []

    def path(self, lean=None):
        n = len(self.nominal); stop = int(round(self.planned[0] * 100))
        return dict(super().path(lean), nominal=True, q=self.nominal, t=np.arange(n) * .01, stop_row=stop, go_row=stop + 50, lean_rows=np.full(n, .004), T=np.array([1.3, 2., 3.08]), settings=self.Settings, need=[.95, .95])

    def correct(self, path, *a, leg=1, **kw):
        assert path['nominal'] is True      # as the real one: always the result of plan_nominal
        self.clock += self.takes; r = super().correct(path, *a, leg=leg, **kw); mine = slice(0, 2) if leg == 1 else slice(2, 3)
        if path['settings'] is self.Settings: s, T = self.first[leg - 1], np.array(path['T'], float); T[mine] = np.array([1.3, 2.] if leg == 1 else [3.08]) * s / (3.3 if leg == 1 else 3.1); self.T = T
        else:
            f = path['T'][mine][0] / self.T[mine][0]; s = np.ceil(self.first[leg - 1] * f / .05 - 1e-6) * .05; self.asked.append(round(float(s), 9)); S = path['settings']; self.aims.append(S.use); assert (S.accept, S.rounds) == (.98, 3) and issubclass(path['settings'], self.Settings); T = np.array(path['T'])
            np.testing.assert_allclose(np.delete(path['T'], range(3)[mine]), np.delete(self.T, range(3)[mine]))      # the other leg keeps its time
            x = self.answers.pop(0) if self.answers else s
            if isinstance(x, Exception): raise x
            s = x
        n = int(round(s * 100)) + 1; rows = dict(nominal=False, q=np.zeros((n, 8)), t=np.arange(n) * .01, lean_rows=np.full(n, .004 if kw.get('q_now') is None else kw['q_now'][8]), stop_row=n - 1 if leg == 1 else 0, go_row=0, T=T, need=[self.share * self.first[leg - 1] / max(s, .01), .9])
        if leg == 1: rows.update(q=np.zeros((n + 100, 8)), t=np.arange(n + 100) * .01, lean_rows=np.full(n + 100, .004))
        t = kw['t_start'] - a[2]; return dict(r, path=dict(r['path'], **rows), t_to_stop_s=t + s, t_to_stop_end_s=t + s + (3.5 if leg == 1 else 1.), margins_mm={k: 60. + s for k in RBF.MARGIN_KEYS}, picture_max_s=10. + s if leg == 1 else None, wall_ms=100.)      # distances and the longest wait at the stop are those of this time, too


class LongerLeg(unittest.TestCase):
    refused = PlannerAdapter.refused
    """A corrected leg that is shorter than the planned one: planned acceleration x (planned / corrected time) squared, against the limit of the planner."""
    def ask(self, leg=2, as_run=None, **kw):
        sp = Legs(**kw); plan, corr = make(sp); None if as_run is None else corr.as_run(as_run); p = plan(STATE, np.eye(4)); got = p['path']; before = id(got), content(got)
        try:
          with mock.patch.object(RBP.time, 'perf_counter', lambda: sp.clock): r = corr(p, [0.] * 6, np.eye(4), 30.6, leg=leg, q_now=None if leg == 1 else [.2] * 8 + [.004], t_start=31.6, posture=PO(30.6))
        except RBF.PathRefusal as e: r = e
        self.assertEqual((id(got), content(got)), before)      # path and settings of the program: the same objects and the same bytes, also after a refusal
        return sp, r

    def test_time_and_acceleration_of_the_planned_legs(self):
        sp = Legs(); got = RBP.legs_of(sp.path(), .01)
        for leg, s, a in ((1, 3.3, .70), (2, 3.1, .767)): self.assertAlmostEqual(got[leg][0], s, places=9); self.assertAlmostEqual(got[leg][1], a, places=6)

    def test_acceleration_in_both_directions(self):
        """A leg that brakes four times as hard as it starts, and the same one the other way round: the largest value is that of the braking, whatever its sign."""
        v = np.r_[np.linspace(0., .8, 201), np.linspace(.8, 0., 51)[1:]]; q = np.zeros((len(v), 8)); q[:, 3] = np.cumsum(v) * .01
        for way in (1., -1.): s, a = RBP.legs_of(dict(q=way * q, stop_row=len(q) - 1, go_row=len(q) - 1), .01)[1]; self.assertAlmostEqual(s, 2.5, places=9); self.assertAlmostEqual(a, 1.6, delta=.02)

    def test_a_replay_asks_as_often_as_the_run(self):
        """The clock decides whether the planner is asked once more. The record names each time that was asked for with its cost; with the record a slower and a faster computer give the result, the refusal and the words of the run. Control: without it they do not."""
        same = lambda a, b: self.assertEqual((type(a), str(a)) if isinstance(a, Exception) else (a['leg_time']['returned_s'], a['t_to_stop_s']), (type(b), str(b)) if isinstance(b, Exception) else (b['leg_time']['returned_s'], b['t_to_stop_s']))
        record = lambda r: dict(json.loads(json.dumps(r.leg_time if isinstance(r, Exception) else r['leg_time'])), t_start=31.6);      # as the driver writes it (_leg_time)
        case = lambda **k: dict(first=(3.3, 3.0), answers=(3.0, 3.0, 3.15), **k)
        for takes, other, calls, stopped in ((.4, .01, 2, .8), (.1, .9, 4, None)):
            with self.subTest(takes=takes):
                _, run = self.ask(**case(takes=takes)); x = record(run); self.assertEqual((x['calls'], len(x['tried']), x['stopped_at_s'] if stopped is None else round(x['stopped_at_s'], 9)), (calls, calls, stopped))
                self.assertEqual([None if t['asked_s'] is None else round(t['asked_s'], 9) for t in x['tried']], [None, 3.05, 3.1, 3.15][:calls]); self.assertTrue(all(abs(t['ms'] - 1e3 * takes) < 1e-6 for t in x['tried']))
                sp, again = self.ask(as_run=[x], **case(takes=other)); same(again, run); self.assertEqual(sum(c[0] == 'correct' for c in sp.calls), calls)
                _, own = self.ask(**case(takes=other)); self.assertNotEqual(isinstance(own, Exception), isinstance(run, Exception))
        no = Refusal('part_wall', ('part', 'wall'), 8.123, 10., 44); _, run = self.ask(first=(3.3, 3.0), answers=(no, 3.1)); self.assertIn('part_wall', record(run)['tried'][1]['refused']); self.assertEqual(record(run)['tried'][2]['got_s'], 3.1)
        good = record(self.ask(**case(takes=.1))[1]); once = record(self.ask()[1]); self.assertEqual((once['calls'], once['stopped_at_s'], len(once['tried'])), (1, None, 1)); same(self.ask(as_run=[once])[1], self.ask()[1])
        for bad, words in (([], 'no further correction'), ([dict(good, leg=1)], "'leg': 1"), ([dict(good, t_start=35.2)], "'t_start': 35.2"), ([dict(good, returned_s=3.4)], 'the planner answered (3.4,), here (3.15'), ([dict(good, tried=good['tried'][:-1] + [dict(good['tried'][-1], got_s=3.4)])], 'the planner answered (3.15'), ([dict(good, tried=good['tried'][:-1] + [dict(asked_s=good['tried'][-1]['asked_s'], refused='part_wall')])], 'the planner answered (3.15'), ([dict(good, tried=good['tried'][:-1])], 'times, here'), ([dict(good, first_s=3.05)], "'first_s': 3.05"), ([{k: v for k, v in good.items() if k != 'stopped_at_s'}], 'recorded choice for leg 2'), ([dict(good, calls=3)], '3 calls of the planner, here 4'), ([dict(good, calls=5)], '5 calls of the planner, here 4'), ([dict(good, calls=5, stopped_at_s=.9)], '5 calls of the planner, here 4')):
            with self.subTest(words, bad=str(bad)[:60]): r = self.ask(as_run=bad, **case())[1]; self.assertIsInstance(r, RBF.PathRefusal); self.assertEqual(r.rule, 'missing input'); self.assertIn(words, str(r))

    def test_not_shorter_or_within_the_limit(self):
        """As long, longer, or shorter with the limit kept (3.10 s planned with 0.767: from 3.04 s on): the planner is asked once and its result is taken as it is."""
        for leg, first in ((2, (3.3, 3.1)), (2, (3.3, 3.5)), (2, (3.3, 3.05)), (1, (3.3, 3.1)), (1, (3.4, 2.)), (1, (3.1, 2.)), (2, (2., 3.1))):
            with self.subTest(leg=leg, first=first):
                sp, r = self.ask(leg, first=first); x = r['leg_time']; self.assertEqual((x['calls'], x['asked_s'], x['returned_s'], x['acceleration']), (1, None, x['first_s'], x['acceleration_first'])); self.assertLessEqual(x['acceleration'], .8); self.assertEqual(sum(c[0] == 'correct' for c in sp.calls), 1); self.assertEqual(sp.asked, []); self.assertAlmostEqual(RBP.lasts(r['path'], leg), first[leg - 1]); self.assertEqual(r['wall_ms'], 100.)

    def test_next_time_that_keeps_the_limit(self):
        """f1 leg 2 with 3.00 s instead of 3.10: 0.819 rad/s2. 3.05 s is taken, with all times that count from it; the drift rule of the flow then uses the longer time."""
        sp, r = self.ask(first=(3.3, 3.0)); x = r['leg_time']; self.assertEqual(sp.asked, [3.05]); self.assertAlmostEqual(RBP.lasts(r['path'], 2), 3.05); self.assertEqual((x['leg'], round(x['planned_s'], 9), x['first_s'], round(x['asked_s'], 9), round(x['returned_s'], 9), x['calls'], x['limit']), (2, 3.1, 3.0, 3.05, 3.05, 2, .80)); self.assertAlmostEqual(x['acceleration_first'], .767 * (3.1 / 3.) ** 2, places=5); self.assertAlmostEqual(x['acceleration'], .767 * (3.1 / 3.05) ** 2, places=5)
        self.assertAlmostEqual(r['t_to_stop_s'], 1. + 3.05); self.assertAlmostEqual(r['t_to_stop_end_s'], 1. + 4.05); self.assertAlmostEqual(r['wall_ms'], 200.); self.assertEqual((r['margins_mm'], r['picture_max_s']), ({k: 63.05 for k in RBF.MARGIN_KEYS}, None)); self.assertAlmostEqual(sp.aims[0], (.95 * 3. / 3.05 * 1.001) ** 2); self.assertEqual(self.ask(first=(3.3, 3.0), need=1.02)[0].aims, [.98])      # the share that this time needs, never more than the planner accepts
        flow = RBF.RunBFlow(None, None, slots=SLOTS, drift=TWO); flow.t_picture, flow.t_image = 29.6, 30.6; need = RBF.PART_OFFSET_MM + 2. * (2. + 3.05 + 1.) + 2.
        for d, ok in ((need + .01, True), (need - .01, False)): self.assertEqual(flow._drift_rule(dict(r, margins_mm={k: d for k in RBF.MARGIN_KEYS}), 2)[0], ok, d)
        sp, r = self.ask(1, first=(2.95, 3.1)); self.assertEqual(sp.asked, [3.1]); self.assertAlmostEqual(RBP.lasts(r['path'], 1), 3.1); self.assertAlmostEqual(r['picture_max_s'], 13.1); self.assertEqual((r['leg_time']['leg'], r['leg_time']['calls']), (1, 2))      # leg 1: 0.70 x (3.30 / t)^2 is kept from 3.09 s on, so 3.00 and 3.05 s are not even asked for
        sp, r = self.ask(planned=(3.3, 3.), acc=(.7, .80 / (3. / 2.9) ** 2 * (1 - 1e-9)), first=(3.3, 2.9)); self.assertEqual((sp.asked, r['leg_time']['calls']), ([], 1))      # just at the limit

    def test_a_time_that_does_not_pass(self):
        """A rule of the planner refuses the next time, or it answers with a time that is still too short: the one after it. No time at all: refused by name, as a limit."""
        no = Refusal('part_wall', ('part', 'wall'), 8.123, 10., 44)
        sp, r = self.ask(first=(3.3, 3.0), answers=(3.0, no, 3.15)); self.assertEqual(sp.asked, [3.05, 3.1, 3.15]); self.assertAlmostEqual(r['leg_time']['returned_s'], 3.15)      # one step beyond the planned time is asked for
        sp, r = self.ask(first=(3.3, 3.0), answers=(3.25,)); self.assertEqual((sp.asked, round(r['leg_time']['asked_s'], 9), round(r['leg_time']['returned_s'], 9)), ([3.05], 3.05, 3.25))      # the planner itself made it longer
        for answers in ((no,), (3.0,)):
            sp, r = self.ask(first=(3.3, 3.0), answers=answers); self.assertEqual(sp.asked, [3.05, 3.1]); self.assertAlmostEqual(r['leg_time']['returned_s'], 3.1); self.assertAlmostEqual(r['wall_ms'], 300.)      # the refused try counts, too
        def end(answers, rule, *texts):
            sp, r = self.ask(first=(3.3, 3.0), answers=answers); self.assertIsInstance(r, RBF.PathRefusal); self.assertEqual((r.rule, RBF.is_rule(r)), (rule, rule not in RBF.ERROR_RULES))
            for text in texts: self.assertIn(text, str(r))
            return sp
        says = 'leg 2 lasts 3.00 s, planned 3.10 s: 0.819 rad/s2 for the reaction of the arm, limit 0.80; no longer time passes, 4 calls of the planner, last 3.15 s: '; soft = Refusal('path solve', None)
        end((3.0,) * 3, 'acceleration limit', says + 'the planner answered with 3.00 s'); end((soft,) * 3, 'acceleration limit', says + 'path solve')
        for answers in ((no,) * 3, (no, 3.0, soft), (soft, no, 3.0)): end(answers, 'part_wall', "('part', 'wall'), value 8.12, limit 10.00, row 44; a longer leg was needed: " + says)      # a distance that a longer leg breaks keeps its name, also when it was not the last answer
        for takes, calls, name, answers in ((.4, 2, 'acceleration limit', (3.0,) * 3), (.3, 3, 'part_wall', (no,) * 3), (.6, 1, 'acceleration limit', ())):      # one more call has to fit into the slot of 1.0 s, counted with the longest one so far
            sp, r = self.ask(first=(3.3, 3.0), answers=answers, takes=takes); self.assertEqual((r.rule, sum(c[0] == 'correct' for c in sp.calls), r.leg_time['calls'], r.leg_time['returned_s'], r.leg_time['acceleration']), (name, calls, calls, None, None)); self.assertIn('no time for one more call, %.2f s of the slot of 1.00 s are used' % (takes * calls), str(r))
        sp = Legs(first=(3.3, 3.0)); plan, corr = make(sp); p = plan(STATE, np.eye(4)); real = sp.correct; sp.correct = lambda path, *a, **k: (lambda r: dict(r, t_to_stop_s=r['t_to_stop_s'] - .05 * (path['settings'] is not Legs.Settings)))(real(path, *a, **k))
        self.refused('missing input', corr, p, [0.] * 6, np.eye(4), 30.6, leg=2, q_now=[.2] * 8 + [.004], t_start=31.6, posture=PO(30.6), text='time to the stop 5.000 s after a leg of 3.05 s, 5.000 s after one of 3.00 s')      # a time that is not that of the rows
        self.assertIn('part_wall', RBF.NEW_PICTURE_RULES); self.assertEqual(len(end((Refusal('missing input', 'x'), 3.1), 'missing input').asked), 1)      # an error of the program is no limit and ends it at once
        for bad in (dict(first=(3.3, 0.)), dict(acc=(.7, np.nan))): sp, r = self.ask(**bad); self.assertEqual((getattr(r, 'rule', None), sp.asked), ('acceleration limit', []), bad)      # no number: refused, not taken
        sp = Legs(); del sp.A_LIM
        with self.assertRaisesRegex(RBF.PathRefusal, 'no A_LIM'): make(sp)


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
