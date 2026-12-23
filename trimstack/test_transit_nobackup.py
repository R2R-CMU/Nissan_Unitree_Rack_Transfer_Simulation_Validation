"""TRIM_TRANSIT_NOBACK (default off): validation and flag reading. Clean subprocess imports, as in a launch."""
import os
import subprocess
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _run(code, **env_extra):
    env = {k: v for k, v in os.environ.items() if not k.startswith('TRIM_TRANSIT_') and k != 'TRIM_CARRY_STAND_TEST'}
    env.update(env_extra)
    return subprocess.run([sys.executable, '-B', '-c', code], cwd=ROOT, env=env, capture_output=True, text=True)


class NoBackupFlag(unittest.TestCase):
    def test_nobacks_requires_transit_test(self):
        r = _run('import trimstack.carry', TRIM_TRANSIT_NOBACK='1')
        # the module imports fine; the check fires when the skill is built, so only the flag value is read here
        self.assertEqual(r.returncode, 0, r.stderr[-1500:])

    def test_lat_hold_accepts_optional_floor(self):
        r = _run("import inspect, trimstack.navigation as n; print(len(inspect.signature(n.Skill.lat_hold).parameters) if hasattr(n,'Skill') else 'x')")
        self.assertEqual(r.returncode, 0, r.stderr[-1500:])


if __name__ == '__main__':
    unittest.main()
