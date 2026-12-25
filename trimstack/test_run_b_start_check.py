"""The start check of run B itself: does it hand in what the engine hands in, and does it find what it is there for?
Needs TRIM_RUN_B_START_RUN (recorded run with order.json, library.json, inhand_calibration.json, wrist_root; read only) and TRIM_RUN_B_START_ENV (settings of a start of run B, NUL separated as from env -0).
Run: python -B -m trimstack.test_run_b_start_check"""
import ast
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from . import run_b_start_check as SC

HERE = Path(__file__).resolve().parent
RUN, SETTINGS = os.environ.get('TRIM_RUN_B_START_RUN'), os.environ.get('TRIM_RUN_B_START_ENV')
GRIP = 'part1-83-66784-c80'
CLEAR = {'part1-83-66784-c42', GRIP, 'part1-83-35696-c42', 'part1-83-35696-c80', 'part1-83-35696-c120', 'part1-123-137929-c42', 'part1-123-137929-c80'}      # 7 of the 13 grips; the other 6 are refused


class SameAsTheEngine(unittest.TestCase):
    def test_calls_of_the_engine(self):
        """If engine.py hands in something else one day, this check has to follow: the lines it repeats are compared as text."""
        calls = [n for n in ast.walk(ast.parse((HERE / 'engine.py').read_text())) if isinstance(n, (ast.Call, ast.Assign))]
        text = [ast.unparse(n) for n in calls]
        for line in ('public_order, public_library = public_job(order, lib)', 'inputs = design_tree(vroot, design.name, all_racks=bool(transfer))', "calibration = dict(X=cal['X'], cov=cal['cov'])",
                     "vroot = build_wrist_root(folder / 'wrist_root') if wrist or dock_wrist else ROOT"):
            self.assertIn(line, text)
        # Two calls since the record of the program files, with run B and without; both hand on the same tuple, which is written once and used in these two places only.
        process = [ast.unparse(n) for n in calls if isinstance(n, ast.Call) and ast.unparse(n.func) == 'ctx.Process']
        self.assertEqual(sorted(process), ["ctx.Process(target=policy_with_program_files, args=(str(folder / 'program_files'),) + policy_args)", 'ctx.Process(target=run_policy, args=policy_args)'])
        given = [n for n in calls if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == 'policy_args']; self.assertEqual(len(given), 1)
        uses = [n.ctx for n in ast.walk(ast.parse((HERE / 'engine.py').read_text())) if isinstance(n, ast.Name) and n.id == 'policy_args']; self.assertEqual(sorted(type(c).__name__ for c in uses), ['Load', 'Load', 'Store'])
        args = [ast.unparse(a) for a in given[0].value.elts]
        self.assertEqual((args[1:4], args[-1]), (['inputs', 'public_order', 'public_library'], 'dict(calibration=calibration) if dock_wrist else None'))
        library = [ast.unparse(n.args[1]) for n in calls if isinstance(n, ast.Call) and ast.unparse(n.func) == 'public_job']; self.assertEqual(library, ['lib'])      # one way only

    def test_stand_in_for_the_continuation(self):
        """Every field that the assembly uses of the continuation exists in the real class and in the stand-in."""
        from . import insert_cont as IC
        used = {n.attr for f in ('run_b_assembly.py',) for n in ast.walk(ast.parse((HERE / f).read_text())) if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id == 'cont'}
        self.assertGreaterEqual(used, {'insert', 'tick_hook', '_finish', 'log'})
        real = {n.attr for n in ast.walk(ast.parse((HERE / 'insert_cont.py').read_text())) if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id == 'self'} | set(dir(IC.Continuation))
        self.assertEqual(used - real, set()); self.assertEqual(used - set(dir(SC.Cont())), set())


@unittest.skipUnless(RUN and SETTINGS, 'needs TRIM_RUN_B_START_RUN and TRIM_RUN_B_START_ENV')
class RealStart(unittest.TestCase):
    def check(self, *args, change=()):
        from .run_b_old_runs import UP_TO_F1; from .test_run_b_live import Start
        env = {k: v for k, v in (x.split('=', 1) for x in Path(SETTINGS).read_text().split('\0') if '=' in x)}
        for k, v in {**UP_TO_F1, 'TRIM_LEG_LOAD': '0', **{k: Start.GOOD[k] for k in ('TRIM_RUN_B_TURN', 'TRIM_RUN_B_TURN_SOURCE')}}.items(): env.setdefault(k, v)      # settings of a start up to f1 do not name them; the turn is that of the own pictures
        env.update(change, TMPDIR=os.environ.get('TMPDIR', tempfile.gettempdir()), PYTHONPATH=str(HERE.parent))
        r = subprocess.run(['taskset', '-c', env['TRIM_RUN_B_CPUS'], sys.executable, '-B', '-m', 'trimstack.run_b_start_check', RUN] + list(args), capture_output=True, text=True, env=env, cwd=str(HERE.parent)); return r.returncode, r.stdout, r.stderr

    def test_the_grip_of_the_run_is_accepted_and_the_planted_faults_are_not(self):
        rc, out, err = self.check(GRIP, '--refuse', 'part1-83-28098-c42', '--refuse', 'part1-123-100632-c42'); self.assertEqual(rc, 0, out + err)
        self.assertIn('accepted, links right_hand_thumb_2_link, right_hand_middle_1_link, right_hand_index_1_link', out); self.assertEqual(out.count('refused as it must be'), 3)
        self.assertRegex(out, r'unfiltered library: refused as it must be: .*must not have: .*contacts'); self.assertRegex(out, r'28098-c42: refused .*right_hand_index_0_link'); self.assertRegex(out, r'100632-c42: refused .*right_wrist_yaw_link'); self.assertTrue(out.rstrip().endswith('RESULT START PATH: PASS'))

    def test_the_check_fails_when_it_has_to(self):
        for args, change, why in ((('part1-83-28098-c42',), {}, 'REFUSED: .*not clear'), ((GRIP, '--refuse', 'part1-83-66784-c42'), {}, 'NOT FOUND: accepted'), (('no-such-grip',), {}, 'ERROR of the check'), ((GRIP,), dict(TRIM_RUN_B_STAGE1_SHA256='0' * 64), 'REFUSED: '), ((GRIP,), dict(TRIM_INSERT_STATE='truth'), 'TRIM_INSERT_STATE=own')):
            with self.subTest(why): rc, out, err = self.check(*args, change=change); self.assertEqual(rc, 1, out); self.assertRegex(out, why); self.assertTrue(out.rstrip().endswith('RESULT START PATH: FAIL'))

    def test_all_grips_of_the_library(self):
        """Links from the geometry against the digits that the library builder saw touching (evaluation side). Known and written down: 6 of 13 grips are refused; none of the accepted ones differs from the library."""
        from . import arm_fk, run_b_assembly as RA
        whole = {c['id']: {x['digit'] for x in c['contacts']} for c in json.loads((Path(RUN) / 'library.json').read_text())['candidates']}; self.assertEqual(len(whole), 13); accepted = {}
        with tempfile.TemporaryDirectory() as work:
            design, _, library, _ = SC.policy_side(RUN, work); m = arm_fk.build_arm_model_from_design(str(design))
            for c in library['candidates']:
                self.assertNotIn('contacts', c)
                try: accepted[c['id']] = {k for k, v in RA.GRASP_LINK.items() if v in RA.grasp_links(m, c)}
                except ValueError as e: self.assertIn('not clear', str(e))
        self.assertEqual(set(accepted), CLEAR); self.assertEqual(accepted, {k: whole[k] for k in CLEAR})

    def test_no_answer_of_the_process(self):
        with mock.patch.object(SC, 'policy_side', return_value=('nowhere', dict(source='S15'), dict(candidates=[dict(id=GRIP)]), {})): r = SC.assemble_like_the_run(RUN, GRIP); self.assertIn('ERROR of the check', r['refusal']); self.assertIsNone(r['links'])


if __name__ == '__main__':
    unittest.main()
