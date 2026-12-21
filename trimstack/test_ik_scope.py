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


if __name__ == '__main__':
    unittest.main()
