"""TRIM_TRANSIT_REST_AIM (default 0 = v15 behaviour): the lateral stop points of the no-back plan, built by the real start() with
the skill mocked. Clean subprocess imports, as in a launch (test_transit_nobackup.py pattern)."""
import os
import subprocess
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLAN = r'''
import json, sys
sys.path.insert(0, %r)
from trimstack import carry as C
m = C.TransferMission.__new__(C.TransferMission)
m._new_skill = lambda *a: None
m._event = lambda *a: 'ev'
m.start(None, 0.5, 0.0, 0.5, None)
print(json.dumps([[leg[0], leg[1], leg[3]] for leg in m.plan if leg[0] == 'lat_hold']))
''' % ROOT


def _run(code, **env_extra):
    env = {k: v for k, v in os.environ.items() if not k.startswith('TRIM_') and k != 'TRIM_ROOT'}
    env.update(TRIM_ROOT=os.environ['TRIM_ROOT'], MUJOCO_GL='egl')
    env.update(env_extra)
    return subprocess.run([sys.executable, '-B', '-c', code], cwd=ROOT, env=env, capture_output=True, text=True)


def _plan(**extra):
    import json
    base = dict(TRIM_TRANSIT_TEST='1', TRIM_TRANSIT_NOBACK='1', TRIM_TRANSIT_NOBACK_LEAD='0.04', TRIM_TRANSIT_SPEEDS='-0.30,-0.40',
                TRIM_INSERT_Y='0.02', TRIM_TRANSIT_STOP_SHIFT='0.03', TRIM_TRANSIT_NOBACK_FLOOR='0.34')
    base.update(extra)
    r = _run(PLAN, **base)
    return r, (json.loads(r.stdout.strip().splitlines()[-1]) if r.returncode == 0 and r.stdout.strip() else None)


class RestAimPlan(unittest.TestCase):
    def test_unset_stop_points_are_v15_sums(self):
        r, legs = _plan()
        self.assertEqual(r.returncode, 0, r.stderr[-1500:])
        expect = 0.02 + 0.04 + 0.03          # INSERT_Y + lead + STOP_SHIFT, the v15 order of additions
        self.assertEqual([x[2] for x in legs], [expect, expect])

    def test_zero_equals_unset(self):
        r0, legs0 = _plan()
        r1, legs1 = _plan(TRIM_TRANSIT_REST_AIM='0')
        self.assertEqual(r1.returncode, 0, r1.stderr[-1500:])
        self.assertEqual(legs0, legs1)

    def test_set_shifts_both_legs_exactly(self):
        r, legs = _plan(TRIM_TRANSIT_REST_AIM='-0.0914')
        self.assertEqual(r.returncode, 0, r.stderr[-1500:])
        expect = (0.02 + 0.04 + 0.03) + (-0.0914)
        self.assertEqual([x[0] for x in legs], ['lat_hold', 'lat_hold'])
        # tolerance 1e-12 m: the shifted sum is taken in another order than expect (float rounding, about 1.4e-15 seen)
        self.assertAlmostEqual(legs[0][2], expect, delta=1e-12)
        self.assertAlmostEqual(legs[1][2], expect, delta=1e-12)
        self.assertEqual([x[1] for x in legs], [-0.30, -0.40])

    def test_no_back_off_plan_ignores_the_aim(self):
        r0, legs0 = _plan(TRIM_TRANSIT_NOBACK='0')
        r1, legs1 = _plan(TRIM_TRANSIT_NOBACK='0', TRIM_TRANSIT_REST_AIM='-0.0914')
        self.assertEqual(r0.returncode, 0, r0.stderr[-1500:])
        self.assertEqual(r1.returncode, 0, r1.stderr[-1500:])
        self.assertEqual(legs0, legs1)

    def test_bounds(self):
        for ok in ('-0.20', '0.20', '-0.0914'):
            r = _run('import trimstack.carry', TRIM_TRANSIT_REST_AIM=ok)
            self.assertEqual(r.returncode, 0, ok + ' ' + r.stderr[-800:])
        for bad in ('0.25', '-0.2001', 'nan', 'inf', '-inf'):
            r = _run('import trimstack.carry', TRIM_TRANSIT_REST_AIM=bad)
            self.assertNotEqual(r.returncode, 0, bad)
            self.assertIn('TRIM_TRANSIT_REST_AIM', r.stderr, bad)


if __name__ == '__main__':
    unittest.main()
