"""No-physics test of the real TransferMission._start_dest with the close-out launch environment (review 2026-12-23:
a bare DEST_WINDOW_BAND in carry._start_dest crashed the first run at the destination start, and no test had called it).

Each case runs in a subprocess, because the flags are read at import time. The mission object is built without
__init__ (no MuJoCo model, no sensors); the base NavMission._start_dest is replaced by a stub; the destination
approach is a stub object with the fields the start code writes or reads. Nothing here runs physics."""
import json, os, subprocess, sys, tempfile, unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY = sys.executable

LAUNCH_ENV = dict(TRIM_ONE_CONTROLLER='1', TRIM_ONE_NEW='1', TRIM_ONE_CLOSEOUT='1', TRIM_LEG_ODOMETRY='1',
                  TRIM_SENSOR_WAIT_S='300', TRIM_PART_MONITOR='1', TRIM_LEFT_FOLD='1')

SCRIPT = r'''
import json, sys, types
import numpy as np
from unittest import mock
from trimstack import carry, navigation as nav, closeout as C
M = carry.TransferMission
self = object.__new__(M)
base_calls = []
class Dest(types.SimpleNamespace):
    pass
dest = Dest(goal=np.array([-0.51, 0.0725]), t=0.0, retry_log=[], retry_ex_m=0.05, retry_yaw_rad=0.1,
            MAX_RETRIES=2, window=(0.03, 0.05), range_tol=0.05, job=None, m=None)
self.dest = dest
self.carry = None
with mock.patch.object(nav.Mission, "_start_dest", lambda s: base_calls.append(1)):
    result = {}
    try:
        M._start_dest(self)
        result['ok'] = True
    except Exception as e:
        result['ok'] = False
        result['error'] = '%s: %s' % (type(e).__name__, e)
result['base_called'] = len(base_calls)
result['goal'] = [float(x) for x in dest.goal]
result['window'] = [float(x) for x in dest.window]
result['range_tol'] = float(dest.range_tol)
result['retry_events'] = [r.get('event') for r in dest.retry_log]
result['closeout_flag'] = bool(nav.ONE_CLOSEOUT)
result['spec_ok'] = any(r.get('event') == 'one spec' for r in dest.retry_log)
print('RESULT ' + json.dumps(result))
'''


SPEC = {}


def run_start(extra_env=None):
    spec = SPEC['path']
    env = dict(os.environ)
    for k in list(env):
        if k.startswith('TRIM_'):
            del env[k]
    env.update(LAUNCH_ENV)
    env['TRIM_ONE_SPEC'] = spec
    env['PYTHONPATH'] = ROOT
    env.update(extra_env or {})
    p = subprocess.run([PY, '-B', '-c', SCRIPT], cwd=ROOT, env=env, capture_output=True, text=True, timeout=110)
    line = [l for l in p.stdout.splitlines() if l.startswith('RESULT ')]
    if not line:
        raise AssertionError('no result; stderr: ' + p.stderr[-1500:])
    return json.loads(line[-1][len('RESULT '):])


class StartDestLaunchPath(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import tempfile
        from trimstack import closeout as C
        d = tempfile.mkdtemp(prefix='spec')
        SPEC['path'] = os.path.join(d, 'closeout_spec.json')
        with open(SPEC['path'], 'w') as fh:
            json.dump(C.closeout_spec(), fh)

    def test_launch_environment_starts_the_destination(self):
        r = run_start()
        self.assertTrue(r['ok'], r.get('error'))
        self.assertEqual(r['base_called'], 1)
        self.assertTrue(r['closeout_flag'])
        self.assertTrue(r['spec_ok'])
        self.assertAlmostEqual(r['goal'][0], -0.38, places=9)     # the close-out aim from the spec
        self.assertAlmostEqual(r['goal'][1], 0.02, places=9)
        self.assertAlmostEqual(r['range_tol'], 0.06, places=9)

    def test_window_band_with_spec_is_refused_not_crashed(self):
        r = run_start({'TRIM_DEST_WINDOW_BAND': '1'})
        self.assertFalse(r['ok'])
        self.assertIn('does not combine', r.get('error', ''))


if __name__ == '__main__':
    unittest.main()
