"""Scope of the wrist-IK restart flag (TRIM_PLACE_IK_RESTART). Development; gate pending.
The restart is an attribute of the placement planner's arm only. Carry and pick arms must behave the same with the
environment flag set or unset, and a successful solve must be bit-identical either way. Needs TRIM_ROOT (model);
skips without it. No simulation is stepped."""
import hashlib
import json
import os
import subprocess
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = os.environ.get('TRIM_ROOT')
REPO = Path(__file__).resolve().parent.parent

PROBE = r'''
import hashlib, json, os, sys
import numpy as np, mujoco as mj
from trimstack.motion import _Arm, Unreachable
from pathlib import Path
arm = _Arm(Path(os.environ['TRIM_ROOT']))
seed = arm.d.qpos.copy()
mj.mj_kinematics(arm.m, arm.d)
xyz0 = arm.d.xpos[arm.hand].copy(); R0 = arm.d.xmat[arm.hand].reshape(3, 3).copy()
out = {'default_ik_restart': arm.ik_restart}
try:
    q = arm.solve(seed, xyz0 + np.array([0.01, 0., 0.]), R0)
    out['ok_sha'] = hashlib.sha256(np.asarray(q, float).tobytes()).hexdigest()
except Unreachable as exc:
    out['ok_sha'] = 'unreachable: ' + str(exc)
try:
    arm.solve(seed, np.array([5., 5., 5.]), R0)
    out['far'] = 'returned'
except Unreachable:
    out['far'] = 'raised'
print(json.dumps(out))
'''


def _probe(env_value):
    env = dict(os.environ, TRIM_ROOT=ROOT, MUJOCO_GL='egl', OMP_NUM_THREADS='1', PYTHONPATH=str(REPO))
    env.pop('TRIM_PLACE_IK_RESTART', None)
    if env_value is not None:
        env['TRIM_PLACE_IK_RESTART'] = env_value
    res = subprocess.run([sys.executable, '-B', '-c', PROBE], env=env, capture_output=True, text=True, timeout=600)
    if res.returncode != 0:
        raise RuntimeError(res.stderr[-2000:])
    return json.loads(res.stdout.strip().splitlines()[-1])


def _motion_clock():
    from trimstack.motion import DEADLINE_CLOCK
    return DEADLINE_CLOCK


@unittest.skipUnless(ROOT, 'needs TRIM_ROOT (model)')
class IkRestartScope(unittest.TestCase):
    def test_flag_does_not_reach_carry_arm(self):
        unset = _probe(None)
        set_ = _probe('1')
        self.assertFalse(unset['default_ik_restart'])
        self.assertFalse(set_['default_ik_restart'], 'env flag must not switch on restarts for a default arm')
        self.assertEqual(set_['far'], 'raised', 'a failing solve on a carry-style arm must still raise with the flag set')
        self.assertEqual(unset['far'], set_['far'])

    def test_successful_solve_bit_identical_with_flag(self):
        unset = _probe(None)
        set_ = _probe('1')
        self.assertEqual(unset['ok_sha'], set_['ok_sha'])
        self.assertFalse(unset['ok_sha'].startswith('unreachable'), 'probe target should be reachable')


@unittest.skipUnless(ROOT, 'needs TRIM_ROOT (model)')
class RestartBudget(unittest.TestCase):
    """A restart loop past the arm deadline refuses (Unreachable) at once, well before the 55 s search budget."""

    def _far_arm(self):
        from pathlib import Path
        from time import perf_counter
        import mujoco as mj
        from trimstack.motion import _Arm
        arm = _Arm(Path(ROOT))
        arm.ik_restart = True
        seed = arm.d.qpos.copy()
        mj.mj_kinematics(arm.m, arm.d)
        R0 = arm.d.xmat[arm.hand].reshape(3, 3).copy()
        return arm, seed, R0, _motion_clock()

    def test_expired_deadline_refuses_without_restarts(self):
        from trimstack.motion import Unreachable
        arm, seed, R0, perf_counter = self._far_arm()
        arm.deadline = perf_counter() - 1.
        t0 = perf_counter()
        with self.assertRaises(Unreachable) as cm:
            arm.solve(seed, np.array([5., 5., 5.]), R0)
        self.assertIn('restart budget', str(cm.exception))
        self.assertLess(perf_counter() - t0, 1.0)

    @unittest.skipIf(os.environ.get('TRIM_PLAN_CPU_BUDGET') == '1', 'sleep uses no CPU; CPU-budget clock tested in test_plan_cpu_budget')
    def test_restart_loop_stops_at_deadline(self):
        # Each restart solve is stubbed to fail after 0.1 s, so the loop would take 2 s for 20 restarts.
        # With a 0.5 s deadline it must stop after a few restarts and raise the budget refusal.
        from time import sleep
        from unittest import mock
        from trimstack.motion import Unreachable
        arm, seed, R0, perf_counter = self._far_arm()
        calls = []
        def slow_fail(*a, **k):
            calls.append(1); sleep(0.1); return None
        arm.deadline = perf_counter() + 0.5
        t0 = perf_counter()
        with mock.patch.object(arm, '_solve_once', side_effect=slow_fail):
            with self.assertRaises(Unreachable) as cm:
                arm.solve(seed, np.array([5., 5., 5.]), R0)
        elapsed = perf_counter() - t0
        self.assertIn('restart budget', str(cm.exception))
        self.assertLess(elapsed, 1.5, 'the loop must stop near the deadline, not after all restarts')
        self.assertLess(len(calls), 20)

if __name__ == '__main__':
    unittest.main()
