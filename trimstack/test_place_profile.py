"""Tests for the opt-in placement profile TRIM_PLACE_PROFILE=bench-ms (NOTES 39bb). Development; gate pending.

Flags are read at import, so each case runs in a child interpreter. The planner is a stub that records the keyword
arguments it receives, so no simulator is needed."""
import inspect
import os
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RELEASE = ('TRIM_PLACE_SUPPORTED_RELEASE', 'TRIM_RELEASE_SWEPT', 'TRIM_RELEASE_START_DEPTH', 'TRIM_SETDOWN_PRELOAD',
           'TRIM_RETRACT_REVERSED')


def _run(code, env_extra):
    env = dict(os.environ)
    for k in ('TRIM_PLACE_PROFILE',) + RELEASE + ('TRIM_PLACE_STAGED_SEARCH', 'TRIM_PLACE_NUDGE_SEARCH',
                                                  'TRIM_PLACE_WAIST_SEARCH', 'TRIM_PLACE_MEASURED_FINGERS'):
        env.pop(k, None)
    env.update(env_extra)
    head = "import sys; sys.path.insert(0, %r)\n" % str(ROOT)
    return subprocess.run([sys.executable, '-B', '-c', head + code], cwd=str(ROOT), env=env, capture_output=True,
                          text=True, timeout=120)


class ProfileRefusals(unittest.TestCase):
    def test_unknown_profile_is_refused(self):
        out = _run('import trimstack.transfer_place', {'TRIM_PLACE_PROFILE': 'bench-xx'})
        self.assertNotEqual(out.returncode, 0)
        self.assertIn('unknown TRIM_PLACE_PROFILE', out.stderr)

    def test_conflicting_search_flag_is_refused(self):
        out = _run('import trimstack.transfer_place', {'TRIM_PLACE_PROFILE': 'bench-ms', 'TRIM_PLACE_STAGED_SEARCH': '1'})
        self.assertNotEqual(out.returncode, 0)
        self.assertIn('conflicts with TRIM_PLACE_STAGED_SEARCH=1', out.stderr)

    def test_explicit_zero_release_flag_is_refused(self):
        out = _run('import trimstack.transfer_place', {'TRIM_PLACE_PROFILE': 'bench-ms', 'TRIM_RETRACT_REVERSED': '0'})
        self.assertNotEqual(out.returncode, 0)
        self.assertIn('TRIM_RETRACT_REVERSED=0', out.stderr)

    def test_profile_sets_release_flags_before_insert_plan(self):
        out = _run('import trimstack.transfer_place as t\nfrom trimstack import insert_plan as ip\n'
                   'print(t.PLACE_PROFILE, ip.SUPPORTED_RELEASE, ip.RELEASE_SWEPT, ip.RELEASE_START_DEPTH, '
                   'ip.SETDOWN_PRELOAD_ON, ip.RETRACT_REVERSED)', {'TRIM_PLACE_PROFILE': 'bench-ms'})
        self.assertEqual(out.returncode, 0, out.stderr[-1500:])
        self.assertEqual(out.stdout.split(), ['bench-ms', 'True', 'True', 'True', 'True', 'True'])

    def test_profile_refuses_without_planning_only_ack(self):
        out = _run(PLAN_CHILD, {'TRIM_PLACE_PROFILE': 'bench-ms'})
        self.assertNotEqual(out.returncode, 0)
        self.assertIn('TRIM_PLACE_PROFILE_ACK', out.stderr)

    def test_off_is_inert(self):
        out = _run('import trimstack.transfer_place as t\nprint(repr(t.PLACE_PROFILE), t.profile_record())', {})
        self.assertEqual(out.returncode, 0, out.stderr[-1500:])
        self.assertEqual(out.stdout.split(), ["''", 'None'])


PLAN_CHILD = r'''
import numpy as np
import trimstack.transfer_place as t
from trimstack import insert_plan as ip
calls = {}
class Arm:
    order = np.arange(7)
    ik_restart = False
class FakePlanner:
    def __init__(self, *a, **k):
        self.arm = Arm(); self.report = {'failure': None}; self.arm.order = np.arange(7)
    def plan(self, q_hold, T, cand, **kw):
        calls.update(kw); calls['q_hold'] = np.array(q_hold); return ['seg']
    def plan_staged_search(self, *a, **k):
        raise AssertionError('staged search must not run under bench-ms')
ip.InsertPlanner = FakePlanner
q = np.arange(43, dtype=float) / 100.   # plan_joints: q_hold[7:50]
segs, rep = t.plan_insert('/unused', np.zeros(7), np.eye(4), q, 'cand', np.arange(7), 'D01', 'part1')
assert segs == ['seg']
assert calls['closed_from_hold'] is True and calls['squeeze'] == 0.0
assert np.array_equal(calls['hold_fingers'], q[-7:])
assert set(calls) <= {'hold_fingers', 'closed_from_hold', 'squeeze', 'push', 'raise_order', 'stop_insert', 'place', 'open_order',
    'lean_wall', 'release_mode', 'open_frac', 'insert_depth_m', 'part_roll_deg', 'walk_back_m', 'stop_m', 'retract_reverse',
    'retract_nudge_m', 'retract_nudge_dir', 'hand_part_override_mm', 'finger_open', 'release_order', 'q_hold'}
assert rep['place_profile']['name'] == 'bench-ms' and rep['place_profile']['SUPPORTED_RELEASE'] is True
print('OK')
'''


class ProfilePlanCall(unittest.TestCase):
    def test_profile_call_uses_encoder_fingers_and_no_search(self):
        out = _run(PLAN_CHILD, {'TRIM_PLACE_PROFILE': 'bench-ms', 'TRIM_PLACE_PROFILE_ACK': 'planning-only'})
        self.assertEqual(out.returncode, 0, out.stderr[-2000:])
        self.assertEqual(out.stdout.strip().split()[-1], 'OK')


class NoTruthInTheProfilePath(unittest.TestCase):
    """Static leakage check over the code that runs with the profile on (non-empty blocks, checked by source)."""

    def test_profile_code_has_no_truth_reference(self):
        from trimstack import transfer_place as tp
        blocks = [inspect.getsource(tp._plan_profile), inspect.getsource(tp.profile_record)]
        for b in blocks:
            self.assertGreater(len(b), 200)
            for word in ('truth', 'T_truth', 'evaluation', 'carry_eval'):
                self.assertNotIn(word, b, word)
        carry = (ROOT / 'trimstack' / 'carry.py').read_text()
        i = carry.index("if rep.get('place_profile') is not None")
        self.assertNotIn('truth', carry[i:i + 300])


class PlacementRefusalStops(unittest.TestCase):
    """A refused placement plan stops and holds; it never executes an earlier or any other plan (NOTES 39bb, carry.py).
    Structural checks on carry.py: there is one planning call site, guarded so it runs once; the SegmentTrack is built only
    after the planner call succeeds; the stop reason is returned before any placement track is stepped."""

    def setUp(self):
        self.src = (ROOT / 'trimstack' / 'carry.py').read_text()

    def test_plan_call_runs_only_before_any_plan_or_refusal(self):
        guard = 'if self.place is None and self.place_status is None:'
        self.assertEqual(self.src.count(guard), 1)
        i = self.src.index(guard)
        self.assertLess(i, self.src.index('if self._place_begin(obs) is False and self.place_status is None:'))

    def test_track_is_built_only_after_a_successful_plan(self):
        built = self.src.index('self.place = tplace.SegmentTrack(segs,')
        call = self.src.index('segs, rep = tplace.plan_insert(')
        handler = self.src.index("return reject('placement setup: %s: %s'")
        self.assertLess(call, handler)
        self.assertLess(handler, built)
        self.assertEqual(self.src.count('self.place = tplace.SegmentTrack('), 1)

    def test_refusal_returns_the_stop_before_any_track_step(self):
        reason = self.src.index("if self.place_status is not None:\n            return 'place not placed: '")
        step = self.src.index('cmd, stalled = self.place.step(obs.joints, obs.rates, a.order)')
        self.assertLess(reason, step)
        self.assertIn('tau[self.idx] = self._pick_law(obs.joints, obs.rates)[self.idx]', self.src)


if __name__ == '__main__':
    unittest.main()
