"""Tests for the load-independent planner budget (TRIM_PLAN_CPU_BUDGET, NOTES 39ba). Development; gate pending.

The clocks are read at import, so the on and off cases run in child interpreters. The staged search test drives the
budget with a deterministic counting clock, so no wall time is involved."""
import os
import subprocess
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _run_code(code, env_extra):
    env = dict(os.environ)
    env.pop('TRIM_PLAN_CPU_BUDGET_ACK', None)
    env.pop('TRIM_PLAN_CPU_BUDGET', None)
    env.update(env_extra)
    env.setdefault('TRIM_PLAN_CPU_BUDGET', '1')
    env['TRIM_PLAN_CPU_BUDGET_ACK'] = 'planner-only'
    head = "import sys; sys.path.insert(0, %r)\n" % str(ROOT)
    return subprocess.run([sys.executable, '-B', '-c', head + code], cwd=str(ROOT), env=env, capture_output=True, text=True, timeout=120)


def _child(flag):
    env = dict(os.environ)
    env.pop('TRIM_PLAN_CPU_BUDGET_ACK', None)
    if flag is None:
        env.pop('TRIM_PLAN_CPU_BUDGET', None)
    else:
        env['TRIM_PLAN_CPU_BUDGET'] = flag
        env['TRIM_PLAN_CPU_BUDGET_ACK'] = 'planner-only'
    code = ("import sys, time\nsys.path.insert(0, %r)\nfrom trimstack import motion as m\n" % str(ROOT) +
            "print(m.PLAN_CPU_BUDGET, m.DEADLINE_CLOCK is time.perf_counter, m.DEADLINE_CLOCK is time.process_time,"
            " m.SEARCH_CLOCK is time.time, m.SEARCH_CLOCK is time.process_time)")
    out = subprocess.run([sys.executable, '-B', '-c', code], cwd=str(ROOT), env=env, capture_output=True, text=True, timeout=120)
    if out.returncode != 0:
        raise RuntimeError(out.stderr[-2000:])
    return out.stdout.split()


class CpuBudgetClocks(unittest.TestCase):
    def test_flag_off_keeps_the_wall_clocks(self):
        # off (unset or '0'): the same clock objects as before the option existed
        for flag in (None, '0'):
            got = _child(flag)
            self.assertEqual(got, ['False', 'True', 'False', 'True', 'False'], flag)

    def test_flag_on_uses_process_cpu_time(self):
        got = _child('1')
        self.assertEqual(got, ['True', 'False', 'True', 'False', 'True'])

    def test_flag_on_without_acknowledgement_fails_loudly(self):
        env = dict(os.environ, TRIM_PLAN_CPU_BUDGET='1')
        env.pop('TRIM_PLAN_CPU_BUDGET_ACK', None)
        out = subprocess.run([sys.executable, '-B', '-c', 'import sys; sys.path.insert(0, %r); import trimstack.motion' % str(ROOT)],
                             cwd=str(ROOT), env=env, capture_output=True, text=True, timeout=120)
        self.assertNotEqual(out.returncode, 0)
        self.assertIn('planner-only', out.stderr)


class WallBackstop(unittest.TestCase):
    def test_default_backstop_is_under_the_sensor_guard(self):
        out = _run_code("import trimstack.insert_plan as ip\nprint(ip.WALL_BACKSTOP_S, ip.ENGINE_PLAN_BUDGET_S)", {})
        self.assertEqual(out.returncode, 0, out.stderr[-1500:])
        wall, budget = (float(x) for x in out.stdout.split())
        self.assertLess(wall, 70.0)
        self.assertLessEqual(budget, wall)

    def test_backstop_refuses_a_search_that_runs_past_it_in_cpu_mode(self):
        # a screen that sleeps past a 0.3 s backstop is refused after the screen (between units), with the flag on
        code = """
import time, numpy as np
from trimstack import insert_plan as ip
assert ip.PLAN_CPU_BUDGET and ip.WALL_BACKSTOP_S == 0.3
class _Arm: deadline = None
class P(ip.InsertPlanner):
    def __init__(self):
        self.torso_align = None; self.torso_end = None; self.report = {}; self.arm = _Arm()
    def _waist_pairs(self, *a, **k):
        time.sleep(0.6); return ([], None, None, [], [])
try:
    P().plan_staged_search(None, None, None, budget_s=1000.)
    print('NOT REFUSED')
except ip.Unreachable as exc:
    print('REFUSED', str(exc)[:40])
"""
        out = _run_code(code, {'TRIM_PLAN_CPU_WALL_BACKSTOP_S': '0.3'})
        self.assertEqual(out.returncode, 0, out.stderr[-1500:])
        self.assertIn('REFUSED planning budget exceeded', out.stdout)


class CountingClock(unittest.TestCase):
    """The search budget is a count of clock reads, so a refusal is the same under any host load."""

    def test_budget_refusal_is_deterministic_with_a_counting_clock(self):
        from . import insert_plan as ip
        calls = {'n': 0}

        def tick():
            calls['n'] += 1
            return float(calls['n'])
        old_s, old_d = ip.SEARCH_CLOCK, ip.DEADLINE_CLOCK
        ip.SEARCH_CLOCK = tick
        ip.DEADLINE_CLOCK = tick
        try:
            planner = ip.InsertPlanner.__new__(ip.InsertPlanner)
            planner.torso_align = None
            planner.torso_end = None
            planner.report = {}

            class _Arm:
                deadline = None
            planner.arm = _Arm()
            planner._waist_pairs = lambda *a, **k: ([], None, None, [], [])
            with self.assertRaises(ip.Unreachable) as cm:
                planner.plan_staged_search(None, None, None, budget_s=2.5)
            self.assertIn('planning budget exceeded', str(cm.exception))
        finally:
            ip.SEARCH_CLOCK, ip.DEADLINE_CLOCK = old_s, old_d


if __name__ == '__main__':
    unittest.main()
