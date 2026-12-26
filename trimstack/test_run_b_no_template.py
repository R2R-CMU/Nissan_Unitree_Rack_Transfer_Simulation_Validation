"""Run B (TRIM_RUN_B=1) takes no insert template: a set variable is refused by name at the launch check and in the program, no path file is opened, and the function in place of the path provider refuses when it is called.
All other modes keep the file and its hash. Needs TRIM_ROOT; the part with the real mission needs TRIM_RUN_B_RECORD, TRIM_RUN_B_RECORD_ENV and TRIM_MODELS. Run: python -B -m trimstack.test_run_b_no_template"""
import ast
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import types
import unittest
from pathlib import Path

import mujoco
import numpy as np

from . import carry
from . import insert_arm as IA
from . import insert_cont as IC
from . import launch_check
from .test_waist_mission import RUN, SETTINGS, settings, write_only_in

NAME = 'TRIM_INSERT_CONSTANT_TEMPLATE'
BASE = dict(TRIM_INSERT_CONT='insert', TRIM_INSERT_STATE='own', TRIM_INSERT_ARM_PATH='constant', TRIM_INSERT_NO_RETARGET='1')
MODEL = mujoco.MjModel.from_xml_path(os.path.join(os.environ.get('TRIM_ROOT', '.'), 'g1_free.xml'))
OTHER = ({}, dict(TRIM_RUN_B=''), dict(TRIM_RUN_B='0'), dict(TRIM_RUN_B='rest'))      # every mode that is not run B
REFUSED = 'TRIM_RUN_B=1 takes no insert template: %s must be unset' % NAME


class Files(unittest.TestCase):
    """The rule itself, for every mode, in the program (carry.insert_path_file) and in the launch check."""
    seen = None                    # every file that this process opens, by whatever call, while it is a list

    @classmethod
    def setUpClass(cls):
        sys.addaudithook(lambda e, a: cls.seen.append(os.fsdecode(a[0])) if e == 'open' and cls.seen is not None and isinstance(a[0], (str, bytes, os.PathLike)) else None)
        cls.place = tempfile.TemporaryDirectory(); cls.addClassCleanup(cls.place.cleanup); cls.file = os.path.join(cls.place.name, 'path.npz'); np.savez(cls.file, posture_names=np.array(['a']), posture_values=np.array([1.])); cls.sha = hashlib.sha256(Path(cls.file).read_bytes()).hexdigest()

    def files(self, seen):
        """Every opened file of a case except those of the interpreter itself."""
        return [f for f in seen if not f.endswith(('.py', '.pyc', '.so'))]

    def program(self, **env):
        """(result or text of the refusal, opened files of the case)"""
        Files.seen = []
        try: r = carry.insert_path_file(dict(BASE, **env))
        except ValueError as e: r = str(e)
        seen, Files.seen = Files.seen, None; return r, self.files(seen)

    def check(self, **env):
        Files.seen = []; lines = [x for x in launch_check.check(dict(BASE, **env)) if x[1].startswith('insert path, ')]; seen, Files.seen = Files.seen, None
        self.assertEqual(len(lines), 1); return lines[0], self.files(seen)

    def test_run_b_takes_no_file(self):
        self.assertEqual(self.program(TRIM_RUN_B='1'), ((IA.NO_TEMPLATE, IA.no_path), [])); self.assertEqual(self.check(TRIM_RUN_B='1'), (('PASS', 'insert path, no template (run B), state mode (carry.py insert branch)'), []))

    def test_run_b_refuses_the_variable(self):
        """Also empty, also with the test switch, and also where the arm path is a file: before anything is opened."""
        for more in ({NAME: self.file}, {NAME: ''}, {NAME: self.file, 'TRIM_TEST_PATH': '1'}, {NAME: self.file, 'TRIM_INSERT_ARM_PATH': self.file}):
            r, opened = self.program(TRIM_RUN_B='1', **more); self.assertIn(REFUSED, r); self.assertEqual(opened, []); line, opened = self.check(TRIM_RUN_B='1', **more); self.assertEqual((line[0], opened), ('REFUSED', [])); self.assertIn(REFUSED, line[1])

    def test_a_stored_path_is_refused_for_run_b_before_it_is_opened(self):
        for more in ({}, {'TRIM_INSERT_STATE': 'truth'}, {'TRIM_TEST_PATH': '1'}):
            line, opened = self.check(TRIM_RUN_B='1', TRIM_INSERT_ARM_PATH=self.file, **more); self.assertEqual((line[0], opened), ('REFUSED', [])); self.assertIn('TRIM_RUN_B=1 takes no stored insert path', line[1])

    def test_which_records_the_test_on_a_record_takes(self):
        from .test_run_b_live import Start
        good = dict(Start.GOOD, TRIM_RUN_B_CPUS='0-15', TRIM_TRANSFER_TICKS='200000'); self.assertEqual(not_usable(good), ''); self.assertEqual(not_usable(dict(good, **{NAME: self.file})), '')
        for more, text in ((dict(TRIM_RUN_B_DRIFT_A_MM='0.1'), 'a of the drift rule is 0.10 mm'), (dict(TRIM_RUN_B_CPUS='0-7'), 'not 0-15'), (dict(TRIM_RUN_B_CPUS=''), 'must name the processors'), (dict(TRIM_TRANSFER_TICKS='90000'), 'ends the simulation inside run B')): self.assertIn(text, not_usable(dict(good, **more)))

    def test_other_modes_keep_the_file_and_its_hash(self):
        for mode in OTHER:
            with self.subTest(mode):
                self.assertEqual(self.program(**mode), ('TRIM_INSERT_ARM_PATH=constant needs %s (the S0-16 path file, for the posture)' % NAME, [])); self.assertIn('needs ' + NAME, self.check(**mode)[0][1])
                r, opened = self.program(**mode, **{NAME: self.file}); self.assertIn('insert path refused: only lead_OUT2', r); self.assertEqual(opened, [self.file]); line, opened = self.check(**mode, **{NAME: self.file}); self.assertEqual((line[0], opened), ('REFUSED', [self.file])); self.assertIn('is not the registered template', line[1])
                r, opened = self.program(**mode, **{NAME: self.file}, TRIM_TEST_PATH='1'); self.assertEqual((r[0], set(opened)), (self.sha, {self.file})); self.assertEqual(r[1](pose=(np.zeros(3), np.array([1., 0., 0., 0.])), joints=np.zeros(8), W=np.eye(4))['posture_values'].tolist(), [1.])
                self.assertEqual(self.check(**mode, **{NAME: self.file}, TRIM_TEST_PATH='1')[0], ('PASS', 'insert path, template sha, state mode (carry.py insert branch)'))
                stop = dict(mode, TRIM_INSERT_ARM_PATH=self.file, TRIM_INSERT_STATE='truth'); r, opened = self.program(**stop); self.assertIn('insert path refused: only lead_OUT2', r); self.assertEqual(opened, [self.file]); self.assertEqual(self.program(**stop, TRIM_TEST_PATH='1'), ((self.sha, None), [self.file]))

    def test_the_carry_has_no_second_way_to_the_file(self):
        """The variable, the provider made from a file and the hash of the registered file stand in insert_path_file only, and the carry takes hash and provider from there."""
        tree = ast.parse(Path(carry.__file__).read_text()); rule = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'insert_path_file'); tree.body.remove(rule); rest = ast.unparse(tree)
        for word in (NAME, 'constant_provider', '6f5960ef'): self.assertNotIn(word, rest)
        self.assertEqual([ast.unparse(n) for n in ast.walk(tree) if isinstance(n, ast.Assign) and 'insert_path_file' in ast.unparse(n)], ['path_sha, path_provider = insert_path_file(os.environ)'])
        made = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and any(k.arg == 'path_provider' for k in n.keywords)]; self.assertEqual([{k.arg: ast.unparse(k.value) for k in n.keywords if k.arg in ('path_provider', 'path_sha')} for n in made], [dict(path_sha='path_sha', path_provider='path_provider')])


class Stub(unittest.TestCase):
    """The one place in insert_cont.py where the provider is called, with the real ArmInsertion.prepare; the module and the driver of run B are stand-ins. A run B with the real driver: class Program and test_waist_mission."""
    def drive(self, provider, run_b=False):
        """(continuation, number of calls of prepare, arm torques of all ticks)"""
        calls = []; mod = types.SimpleNamespace(path_ready=False, path_source=None, q=np.zeros((1, 8)))

        def prepare(*a): calls.append(1); return IA.ArmInsertion.prepare(mod, *a)
        mod.prepare = prepare; mod.adopt = lambda d: (_ for _ in ()).throw(ValueError('a path came'))
        insert = dict(module=mod, arm_delay_s=2., cap_s=60., seated_hold_s=3., require_retarget=False, correction='', path_provider=provider, truth=lambda t: (np.eye(4), np.array([0., 0., .75]), np.array([1., 0., 0., 0.])))
        n = MODEL.nu; a = types.SimpleNamespace(kp=np.ones(n), kd=np.ones(n), limit=np.full(n, 1e3)); law = types.SimpleNamespace(torque=lambda *x, **y: np.zeros(12), step=lambda *x, **y: np.zeros(12))
        c = IC.Continuation(None, MODEL, np.zeros(12, int), lambda *x: law, IC.arm_gains(MODEL, a)[:2], IC.arm_gains(MODEL, a)[2], np.full(12, 1e3), None, log=lambda *x: None, hold_s=20., insert=insert)
        if run_b: insert['run_b'] = types.SimpleNamespace(step=lambda *x: (np.zeros(12), None, ''), track=None, conn=types.SimpleNamespace(state='x'), wrist_request=False)
        c.t0, arm = 0., []
        for k in range(2500):
            legs, tau, reason = c._insert_step_inner(k * .001, np.zeros(43), np.zeros(43), np.zeros(3), np.array([1., 0., 0., 0.]), np.zeros(12)); arm.append(tau)
            if reason: break
        return c, len(calls), arm

    def test_a_call_ends_the_run_refused_and_no_arm_command_comes_out(self):
        c, calls, arm = self.drive(IA.no_path); self.assertEqual((c.state, calls, len(arm)), ('done', 1, 2001)); self.assertIn('FAILED: insert path provider refused at 2.000 s: run B has no insert path', c.reason); self.assertEqual([x for x in arm if x is not None], [])

    def test_the_driver_of_run_b_comes_before_the_only_call(self):
        c, calls, arm = self.drive(IA.no_path, run_b=True); self.assertEqual((c.state == 'done', calls, len(arm), len(c.rows)), (False, 0, 2500, 2500))

    def test_the_refusal_has_its_name_however_it_is_called(self):
        for call in (lambda: IA.no_path(), lambda: IA.no_path(1, 2, 3), lambda: IA.no_path(pose=1, joints=2, W=3)):
            with self.assertRaisesRegex(IA.ArmPathRefused, 'run B has no insert path'): call()


def play(out, design):
    """One process: the real mission with the recorded inputs, until the carry is there. Every file that it opens is noted."""
    opened = []; sys.addaudithook(lambda e, a: opened.append(os.fsdecode(a[0])) if e == 'open' and isinstance(a[0], (str, bytes, os.PathLike)) else None)
    from . import policy
    from .inhand_calibration import load_calibration
    from .sensor_contract import public_job
    run = Path(RUN); meta = json.loads((run / 'order.json').read_text()); config = meta['config']; job, lib = public_job(meta['order'], json.loads((run / 'library.json').read_text())); cal = load_calibration(run / 'inhand_calibration.json')
    mission = policy.Mission(Path(design), job, lib, os.environ['TRIM_MODELS'], policy.settings_for(config), transfer=config['transfer'], dock_inhand=dict(calibration=dict(X=cal['X'], cov=cal['cov'])))
    with np.load(run / 'bus.npz') as z: rows = z['sensors']
    with np.load(run / 'sensors.npz') as z: depth, rgb = z['depth'], z['rgb']
    error, k = '', 0
    try:
        for k in range(len(rows)):
            r = rows[k]; mission.tick(policy.Sample(round(k * .001, 6), r[:43].copy(), r[43:86].copy(), r[86:89].copy(), r[89:92].copy(), *((rgb, depth, .65) if k == 650 else (None, None, None)), r[92:94].copy()))
            if mission.carry is not None: break
    except ValueError as e: error = str(e)
    files, c = list(opened), mission.carry; insert = None if c is None else c._cont.insert
    with open(out, 'x') as f: json.dump(dict(error=error, tick=k, opened=[x for x in files if x == os.environ.get(NAME) or os.path.basename(x).startswith('lead_')], path_sha=insert and insert['path_sha'], provider=insert and insert['path_provider'].name, run_b=bool(insert and insert.get('run_b')), refused=c is not None and c._cont.reason or ''), f)


def not_usable(env):
    """Why the settings of a record cannot be used on this program and these processors, or ''. Only start rules of run B that know nothing of the insert template: a refusal of the carry itself is never a reason to skip."""
    from . import run_b_live as RL
    try: rules = RL.start_rules(env); RL.length_rule(env, rules['run_s']); cpus = sorted(RL.processors(env.get('TRIM_RUN_B_CPUS') or ''))
    except ValueError as e: return str(e)
    return RL.lowest_a(rules['drift']['a_mm'], rules['rest']['height']) or ('' if cpus == list(range(16)) else 'TRIM_RUN_B_CPUS is not 0-15, the test is pinned to these')


@unittest.skipUnless(RUN and SETTINGS, 'needs TRIM_RUN_B_RECORD and TRIM_RUN_B_RECORD_ENV')
class Program(unittest.TestCase):
    def case(self, **more):
        """The settings of test_waist_mission, but what the record itself names for run B counts: a later record has other values than the first ones.
        Allowed are records whose own settings the start rules of today accept on the processors 0-15 (f2 is one); a run up to f1 names none of the later settings and gets those of test_waist_mission. Any other record: skipped with the text of the rule."""
        from .test_shared_design import shared_design
        import trimstack
        named = dict(x.split('=', 1) for x in Path(SETTINGS).read_text().split('\0') if '=' in x); store = str(Path(RUN).parent); own = {k: v for k, v in named.items() if (k.startswith('TRIM_RUN_B_') or k == 'TRIM_LEG_LOAD') and not v.startswith(store)}
        with tempfile.TemporaryDirectory(prefix='run_b_carry_', dir=os.environ.get('TMPDIR')) as d:
            env = settings(d, dict(own, **more)); why = not_usable(env)
            if why: self.skipTest('this record cannot be used here: ' + why)
            start = 'import sys, trimstack; trimstack.__path__[:] = %r; from trimstack import test_run_b_no_template as T; T.write_only_in(%r); T.play(*sys.argv[1:])' % (list(trimstack.__path__), d)
            r = subprocess.run([sys.executable, '-B', '-W', 'ignore', '-c', start, d + '/out.json', str(shared_design(RUN))], env=env, cwd=str(Path(trimstack.__path__[-1]).parent), capture_output=True, text=True, preexec_fn=lambda: os.sched_setaffinity(0, range(16)))
            self.assertEqual(r.returncode, 0, (r.stdout + r.stderr)[-3000:]); return json.loads(Path(d, 'out.json').read_text())

    def test_the_carry_starts_without_a_file_and_refuses_one(self):
        o = self.case(); self.assertEqual((o['error'], o['refused'], o['opened'], o['path_sha'], o['provider'], o['run_b']), ('', '', [], IA.NO_TEMPLATE, 'none (run B)', True)); at = o['tick']
        with tempfile.TemporaryDirectory() as d:
            f = os.path.join(d, 'path.npz'); np.savez(f, posture_names=np.array(['a']), posture_values=np.array([1.])); o = self.case(**{NAME: f, 'TRIM_TEST_PATH': '1'}); self.assertIn(REFUSED, o['error']); self.assertEqual((o['opened'], o['tick'], o['run_b']), ([], at, False))


if __name__ == '__main__':
    unittest.main()
