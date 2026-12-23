"""Whole-path check without physics (2026-12-23): the real TransferMission._start_dest sets a real DestApproach under the
close-out launch environment, and the approach is driven tick by tick with a scripted rack fit whose range follows the
commanded speed (a plant model of range only, with the 0.084 m run-out after a brake). Two runs in subprocesses:
success (stance reached, done) and refusal (every fit refused on heading: no walk, hold with the reason).
No MuJoCo step is taken: Approach.tick uses forward kinematics and the SONIC network only."""
import json, os, subprocess, sys, tempfile, unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORKCELL = os.environ.get('TRIM_ROOT', '')
WEIGHTS = os.environ.get('TRIM_MODELS', '')

DRIVER = r'''
import os, sys, json, numpy as np
from unittest import mock
from trimstack import navigation as nav, carry, policy as P
mode, N, spec = sys.argv[1], int(sys.argv[2]), sys.argv[3]
d = nav.DestApproach(os.environ['TRIM_ROOT'], 'S15', os.environ['TRIM_MODELS'], 0.80, 0.02)
M = carry.TransferMission
mission = object.__new__(M); mission.dest = d; mission.carry = None
with mock.patch.object(nav.Mission, '_start_dest', lambda s: None):
    M._start_dest(mission)
truth = {'r': 0.80, 'v_prev': 0.0, 'coast': 0.0}
def fake_gap(m, dd, depth, last_range, bias, **kw):
    heading = 0.12 if mode == 'refusal' else 0.0
    return (truth['r'], heading, -0.17, 50, {})
walk_ticks, done_t, first = 0, None, None
with mock.patch.object(nav, 'rack_front_gap', fake_gap):
    for k in range(1, N + 1):
        t = k * 0.001
        v = float(getattr(d, '_co_speed', 0.0))
        if v > 0:
            truth['r'] -= v * 0.001; walk_ticks += 1
        if truth['v_prev'] > 0 and v == 0.0:
            truth['coast'] = 0.084                       # run-out after the brake (closeout RUNOUT_MEAN_M)
        if truth['coast'] > 0:
            step = min(0.168 * 0.001, truth['coast']); truth['r'] -= step; truth['coast'] -= step
        truth['v_prev'] = v
        s = P.Sample(t, np.zeros(43), np.zeros(43), np.zeros(3), np.array([0., 0., 9.81]), None, np.zeros((4, 4)), t)
        _, _, _, reason, _ = d.tick(s)
        if reason and first is None:
            first = [round(t, 3), reason]
        if getattr(d, 'dock_rest', False):
            done_t = round(t, 3); break
        if getattr(d, 'reason', '') and first is None:
            first = [round(t, 3), d.reason]
        if getattr(d, 'reason', ''):
            break
info = dict(d.info)
out = dict(mode=mode, walk_ticks=walk_ticks, truth_range=truth['r'], done_t=done_t, first=first,
           dock_rest=bool(getattr(d, 'dock_rest', False)), reason=getattr(d, 'reason', ''),
           closeout_stage=getattr(getattr(d, '_co_st', None), 'stage', None),
           stance_reached_t=info.get('stance_reached_t'), lateral_check=info.get('lateral_check'),
           retry_events=[r.get('event') for r in d.retry_log])
from trimstack.run_record import dest_effective
out['dest_effective_keys'] = len(dest_effective(d, nav))
# writers: the state the run record writes must be JSON-serialisable
json.dumps(info, default=str); json.dumps(d.retry_log, default=str); json.dumps(out, default=str)
print('RESULT ' + json.dumps(out, default=str))
'''


def run(mode, n):
    from trimstack import closeout as C
    tmp = tempfile.mkdtemp(prefix='mpath')
    spec = os.path.join(tmp, 'closeout_spec.json')
    with open(spec, 'w') as fh:
        json.dump(C.closeout_spec(), fh)
    env = {k: v for k, v in os.environ.items() if not k.startswith('TRIM_')}
    env.update(TRIM_ROOT=WORKCELL, TRIM_MODELS=WEIGHTS, MUJOCO_GL='egl', TRIM_ONE_CONTROLLER='1', TRIM_ONE_NEW='1',
               TRIM_ONE_CLOSEOUT='1', TRIM_LEG_ODOMETRY='1', TRIM_ONE_SPEC=spec, OMP_NUM_THREADS='2', PYTHONPATH=ROOT)
    p = subprocess.run([sys.executable, '-B', '-c', DRIVER, mode, str(n), spec], cwd=ROOT, env=env,
                       capture_output=True, text=True, timeout=110)
    line = [l for l in p.stdout.splitlines() if l.startswith('RESULT ')]
    if not line:
        raise AssertionError('no result: ' + p.stderr[-1500:])
    return json.loads(line[-1][len('RESULT '):])


@unittest.skipUnless(WORKCELL and WEIGHTS, 'needs TRIM_ROOT and TRIM_MODELS (the workcell and the SONIC weights)')
class WholePath(unittest.TestCase):
    def test_success_reaches_done_with_a_stop_in_the_window(self):
        r = run('success', 4000)
        self.assertTrue(r['dock_rest'], r)
        self.assertEqual(r['closeout_stage'], 'done')
        self.assertEqual(r['reason'], '')
        self.assertTrue(0.38 <= r['truth_range'] <= 0.44, r['truth_range'])   # the stop, after the run-out
        self.assertIsNotNone(r['stance_reached_t'])
        self.assertIn('one spec', r['retry_events'])

    def test_refusal_holds_with_the_reason_and_never_walks(self):
        r = run('refusal', 4000)
        self.assertFalse(r['dock_rest'])
        self.assertEqual(r['walk_ticks'], 0)
        self.assertAlmostEqual(r['truth_range'], 0.80, places=9)
        self.assertTrue(r['reason'].startswith('Close-out hold: no_fit (fit refused: heading_limit)'), r['reason'])


class RestFlicker(unittest.TestCase):
    """The 9001 run at 46 to 50 s, scripted (2026-12-23): the stop at 0.459 m with yaw bias 0.05, and a sway that keeps the
    rest test flickering. Before the fix the close-out stood in 'rest' with no decision; now it holds inside 6 s."""

    def test_flicker_at_rest_holds_by_timeout(self):
        if not (WORKCELL and WEIGHTS):
            self.skipTest('needs TRIM_ROOT and TRIM_MODELS')
        env = {k: v for k, v in os.environ.items() if not k.startswith('TRIM_')}
        env.update(TRIM_ROOT=WORKCELL, TRIM_MODELS=WEIGHTS, MUJOCO_GL='egl', TRIM_ONE_CONTROLLER='1', TRIM_ONE_NEW='1',
                   TRIM_ONE_CLOSEOUT='1', TRIM_LEG_ODOMETRY='1', TRIM_ONE_SPEC=os.path.join(tempfile.mkdtemp(), 's.json'),
                   OMP_NUM_THREADS='2', PYTHONPATH=ROOT)
        from trimstack import closeout as C
        json.dump(C.closeout_spec(), open(env['TRIM_ONE_SPEC'], 'w'))
        p = subprocess.run([sys.executable, '-B', '-m', 'trimstack.repro_settle', 'flicker'], cwd=ROOT, env=env,
                           capture_output=True, text=True, timeout=110)
        line = [l for l in p.stdout.splitlines() if l.startswith('RESULT ')]
        self.assertTrue(line, p.stderr[-800:])
        r = json.loads(line[-1][len('RESULT '):])
        self.assertFalse(r['dock_rest'])
        # any clear hold inside the timeout: the windowed rest test (2026-12-23) ends the synthetic flicker in brake_timeout;
        # the rest_timeout branch itself is covered by test_closeout_fixes.RestTimeout
        self.assertTrue(r['reason'].startswith('Close-out hold:'), r)
        self.assertLess(r['t_end'], 9.0, r)


class RecordedSway(unittest.TestCase):
    """Stops from the walk with the recorded sway (2026-12-23). REPRO_SWAY_STAND = a recorded stand run (its own stop,
    then quiet); REPRO_SWAY_WALK = a recorded run that keeps moving after its brake (must not decide).
    Stand: coasts 0.048, 0.084, 0.132 end done inside the band, and the decision comes within 2.5 s of the brake.
    Walk: no decision."""

    def _run(self, coast, sway_env):
        sway = os.environ.get(sway_env, '')
        if not (WORKCELL and WEIGHTS and sway):
            self.skipTest('needs TRIM_ROOT, TRIM_MODELS and ' + sway_env)
        from trimstack import closeout as C
        env = {k: v for k, v in os.environ.items() if not k.startswith('TRIM_')}
        env.update(TRIM_ROOT=WORKCELL, TRIM_MODELS=WEIGHTS, MUJOCO_GL='egl', TRIM_ONE_CONTROLLER='1', TRIM_ONE_NEW='1',
                   TRIM_ONE_CLOSEOUT='1', TRIM_LEG_ODOMETRY='1', TRIM_ONE_SPEC=os.path.join(tempfile.mkdtemp(), 's.json'),
                   OMP_NUM_THREADS='2', PYTHONPATH=ROOT, REPRO_SWAY_RUN=sway)
        json.dump(C.closeout_spec(), open(env['TRIM_ONE_SPEC'], 'w'))
        p = subprocess.run([sys.executable, '-B', '-m', 'trimstack.repro_stops', str(coast)], cwd=ROOT, env=env,
                           capture_output=True, text=True, timeout=110)
        line = [l for l in p.stdout.splitlines() if l.startswith('RESULT ')]
        self.assertTrue(line, p.stderr[-800:])
        return json.loads(line[-1][len('RESULT '):])

    def test_stand_short_coast_ends_done_in_band_within_2_5_s(self):
        r = self._run(0.048, 'REPRO_SWAY_STAND')
        self.assertTrue(r['dock_rest'], r)
        self.assertTrue(0.38 <= r['truth_range'] <= 0.48, r)
        self.assertLessEqual(r['settle']['decision']['t'] - r['brake_t'], 2.5, r)

    def test_stand_mid_coast_ends_done_in_band_within_2_5_s(self):
        r = self._run(0.084, 'REPRO_SWAY_STAND')
        self.assertTrue(r['dock_rest'], r)
        self.assertTrue(0.38 <= r['truth_range'] <= 0.48, r)
        self.assertLessEqual(r['settle']['decision']['t'] - r['brake_t'], 2.5, r)

    def test_stand_long_coast_ends_done_in_band_within_2_5_s(self):
        r = self._run(0.132, 'REPRO_SWAY_STAND')
        self.assertTrue(r['dock_rest'], r)
        self.assertTrue(0.38 <= r['truth_range'] <= 0.48, r)
        self.assertLessEqual(r['settle']['decision']['t'] - r['brake_t'], 2.5, r)

    def test_recorded_walk_does_not_decide(self):
        r = self._run(0.084, 'REPRO_SWAY_WALK')
        self.assertFalse(r['dock_rest'], r)
        self.assertTrue(r['reason'].startswith('Close-out hold:'), r)


if __name__ == '__main__':
    unittest.main()
