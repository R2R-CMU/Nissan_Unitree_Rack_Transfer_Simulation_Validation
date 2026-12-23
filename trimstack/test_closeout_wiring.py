"""TRIM_ONE_CLOSEOUT wiring (one-stop arm): flag default off, flag-off constant unchanged, spec valid for read_one_spec."""
import json
import os
import subprocess
import sys
import tempfile
import unittest

from trimstack import closeout as C

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _probe(env_extra):
    env = {k: v for k, v in os.environ.items() if not k.startswith('TRIM_ONE')}
    env.update(env_extra)
    code = ("import trimstack.navigation as n;"
            "print(repr((n.ONE_NEW, n.ONE_CLOSEOUT, n.ONE_STOP_DIST_M)))")
    out = subprocess.run([sys.executable, '-B', '-c', code], cwd=ROOT, env=env, capture_output=True, text=True, timeout=120)
    if out.returncode != 0:
        raise RuntimeError(out.stderr[-800:])
    return eval(out.stdout.strip().splitlines()[-1])


class FlagOffIsUnchanged(unittest.TestCase):
    def test_default_brake_lead_is_the_legacy_value(self):
        new, closeout, lead = _probe({})
        self.assertFalse(new)
        self.assertFalse(closeout)
        self.assertEqual(lead, 0.096)

    def test_closeout_without_new_is_still_off(self):
        new, closeout, lead = _probe({'TRIM_ONE_CLOSEOUT': '1'})
        self.assertFalse(closeout)
        self.assertEqual(lead, 0.096)


class FlagOn(unittest.TestCase):
    def test_closeout_sets_mean_runout_lead(self):
        new, closeout, lead = _probe({'TRIM_ONE_NEW': '1', 'TRIM_ONE_CLOSEOUT': '1'})
        self.assertTrue(new)
        self.assertTrue(closeout)
        self.assertAlmostEqual(lead, 0.141, places=6)   # 0.091 + (live aim 0.43 - goal 0.38), 2026-12-23


class SpecIsValid(unittest.TestCase):
    def test_closeout_spec_passes_read_one_spec(self):
        from trimstack import navigation as nav
        with tempfile.TemporaryDirectory(prefix='closeout-spec-') as d:
            p = os.path.join(d, 'spec.json')
            with open(p, 'w') as f:
                json.dump(C.closeout_spec(), f)
            spec = nav.read_one_spec(p)
        self.assertAlmostEqual(spec['range_m'], 0.38)
        self.assertAlmostEqual(spec['tol_range_m'], 0.06)
        self.assertAlmostEqual(spec['tol_yaw_deg'], 5.0)



class LegTwoTarget(unittest.TestCase):
    """Item 4: under the close-out the leg-2 shift centres the approach on the spec lateral 0.02 after the measured start shift."""

    def test_closeout_shift_value(self):
        self.assertAlmostEqual(0.0725 + 0.0535, 0.126, places=6)
        self.assertAlmostEqual(0.02 - (-0.106), 0.126, places=6)

    def test_flag_off_shift_unchanged(self):
        self.assertEqual(_probe_shift({}), 0.0)           # no TRIM_ONE_NEW: no shift
        self.assertEqual(_probe_shift({'TRIM_ONE_NEW': '1'}), 0.10)

    def test_flag_on_shift(self):
        self.assertAlmostEqual(_probe_shift({'TRIM_ONE_NEW': '1', 'TRIM_ONE_CLOSEOUT': '1'}), 0.0535, places=6)


def _probe_shift(env_extra):
    env = {k: v for k, v in os.environ.items() if not k.startswith('TRIM_ONE')}
    env.update(env_extra)
    code = "import trimstack.navigation as n; print(repr(n.ONE_LEG2_SHIFT_M))"
    out = subprocess.run([sys.executable, '-B', '-c', code], cwd=ROOT, env=env, capture_output=True, text=True, timeout=120)
    if out.returncode != 0:
        raise RuntimeError(out.stderr[-800:])
    return float(out.stdout.strip().splitlines()[-1])


if __name__ == '__main__':
    unittest.main()
