"""Guard: a placement with any solver warning must never score placed.

Static check on the evaluator callers: none of the insert-study tools may pass a hard-coded warnings=0 to
place_eval.score (the final verdict then ignores the simulation's own warnings). Run with:
    python -m unittest trimstack.test_place_eval_warnings
"""
import pathlib
import re
import unittest

ROOT = pathlib.Path(__file__).resolve().parent.parent
TOOLS = ['tools/insert_study/hand_pinch_trial.py', 'tools/insert_study/pinch_force_trial.py',
         'tools/insert_study/pinch_physics_trial.py', 'tools/insert_study/free_settle.py']
PLACED_RULE = re.compile(r"out\['placed'\]\s*=.*warnings\s*==\s*0")


class PlaceEvalWarningGuard(unittest.TestCase):
    def test_tools_do_not_hardcode_zero_warnings(self):
        for rel in TOOLS:
            src = (ROOT / rel).read_text()
            calls = re.findall(r"place_eval\.score\((.*?)\)\n", src, flags=re.S)
            self.assertTrue(calls, rel)
            for call in calls:
                self.assertNotRegex(call, r"warnings\s*=\s*0\s*[,)]?\s*$", rel)
                self.assertRegex(call, r"warnings\s*=", rel)

    def test_placed_requires_zero_warnings(self):
        src = (ROOT / 'trimstack/place_eval.py').read_text()
        self.assertRegex(src, PLACED_RULE)


if __name__ == '__main__':
    unittest.main()
