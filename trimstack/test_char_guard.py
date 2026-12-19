"""Leakage guard for the TRIM_CHAR characterisation (development).

The policy side (char_schedule.py, char_mission.py, and the TRIM_CHAR lines of carry.py and policy.py) must not
reference simulator truth, the scene XML, the scene layout, or the evaluator. Checked statically and behaviourally.
"""
import re
import subprocess
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
POLICY_FILES = ['char_schedule.py', 'char_mission.py']
FORBIDDEN = ['char_eval', 'CharEval', 'scene.xml', 'scene.json', 'xpos', 'xmat', '.contact', 'data.qpos', 'truth']


def _static():
    for name in POLICY_FILES:
        text = (HERE / name).read_text()
        for token in FORBIDDEN:
            assert token not in text, f'{name} references {token!r}'
    # The TRIM_CHAR hooks in carry.py and policy.py: only the lines that name the characterisation.
    for name in ('carry.py', 'policy.py'):
        for line in (HERE / name).read_text().splitlines():
            if 'char' in line.lower() and ('TRIM_CHAR' in line or 'char_' in line or 'Char' in line or 'char_done' in line):
                for token in ('char_eval', 'CharEval', 'scene.xml', 'scene.json', 'xpos', 'xmat', '.contact'):
                    assert token not in line, f'{name} characterisation line references {token!r}: {line.strip()}'


def _behavioural():
    """Importing the policy-side module must not load the evaluator."""
    code = ('import sys, trimstack.char_mission as c;'
            'assert "trimstack.char_eval" not in sys.modules, "evaluator loaded on the policy path";'
            'print("ok")')
    out = subprocess.run([sys.executable, '-B', '-c', code], cwd=str(HERE.parent), capture_output=True, text=True)
    assert out.returncode == 0 and 'ok' in out.stdout, out.stderr[-2000:]


def _schedule():
    from trimstack.char_schedule import parse
    t = parse('turn:1.0:0.42')
    assert t['kind'] == 'turn' and abs(t['angle'] - 1.0) < 1e-12 and abs(t['rate'] - 0.42) < 1e-12
    w = parse('walk:0.2:0.10:3')
    assert w['kind'] == 'walk' and w['sec'] == 3.0 and abs(w['wz'] - 0.10) < 1e-12
    for bad in ('turn:1.0', 'walk:0.2:0.1', 'spin:1:1', 'turn:9:0.4', 'walk:2:0:3'):
        try:
            parse(bad)
        except ValueError:
            continue
        raise AssertionError(f'accepted bad schedule {bad}')


class CharGuard(unittest.TestCase):
    def test_static(self):
        _static()

    def test_schedule(self):
        _schedule()

    def test_behavioural(self):
        _behavioural()


if __name__ == '__main__':
    unittest.main()
