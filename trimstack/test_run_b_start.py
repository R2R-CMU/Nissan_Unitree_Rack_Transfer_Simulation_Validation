"""Start of run B (TRIM_RUN_B=1): everything missing or wrong ends the insert run at once by name, before the walk; the launch check says the same
without a simulation. Wrist model and planner are stand-ins here; the real ones are built in the offline replay of a recorded run.
Needs TRIM_ROOT. Run: python -B -m trimstack.test_run_b_start"""
import ast
import hashlib
import os
import re
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from . import insert_cont as IC
from . import run_b_assembly as RA
from . import run_b_parts as RP
from . import run_b_planner as RPL
from .motion import _model
from .test_run_b_assembly import FakePlanner, pose
from . import test_run_b_live as TL

ROOT = os.environ.get('TRIM_ROOT')
MODEL = _model(Path(ROOT)) if ROOT else None                  # the model of the policy: robot and floor, no part


LIVE_START = ('recipe_run', 'policy', 'engine', 'run_b_assembly', 'insert_cont')      # the programs of a live run and the parts that run B adds
TRUE_FILES = ('trajectory', 'tick_truth', 'evaluation.npz', '_truth.json')          # records of true states: engine.py writes them, for the evaluation after the run
READS = set('load open read_text read_bytes loadtxt genfromtxt fromfile memmap from_xml_path from_binary_path fdopen glob iglob rglob listdir scandir walk iterdir import_module __import__ eval exec spec_from_file_location ZipFile NpzFile copyfile imread SharedMemory check_output Popen system'.split())
BARE = ('open', 'eval', 'exec', '__import__')      # built in, no import needed
LIVE_USES = dict(
    true_files=dict(engine=11, replay=3),            # engine.py: writes them, 11 calls; replay.py: film after the run
    replay={'engine': ['view']},                     # the picture of the station
    places=dict(arm_fk=9, armhold_law=1, carry=6, char_eval=1, engine=10, grasp_bench=5, grasps=4, inhand_calibration=1, inhand_study=1, insert_arm=2,
                insert_cont=2, insert_plan=5, job=4, motion=3, navigation=4, reach_pair_order=2, recipe=1, recipe_run=7, replay=7, run_b_live=1, run_b_parts=2,
                run_b_planner=5, run_record=5, sensor_contract=3, sensor_variants=2, standhold=1, start_tag=2, tablelaw=1, unloaded=2, unloaded_dock=2, vision=3,
                window_band=3))
# places that read a file, search a folder or execute something, per module. All were read one by one: none of them reads a record of true states, except replay.render (film)


def file_uses(folder):
    """Follows every import (also those inside functions) from LIVE_START. true_files: module -> number of texts in the code that contain a name of TRUE_FILES (without program options),
    replay: who takes what from replay.py, places: module -> number of places that name one of READS (called or passed on), subprocess.run or import the bare package; open() for writing does not
    count. Descriptions do not count. A new place in any live module changes the table and has to be looked at, whatever its file is called. Limits, not found: getattr with a name that is
    put together, a reader that is not in READS, code outside the package, and an existing place that gets another path from a setting (the start script sets these paths; stage 1, entry and
    planner are read with their sha256)."""
    have, todo, seen, text, taken, places = {f[:-3] for f in os.listdir(folder) if f.endswith('.py')}, list(LIVE_START), set(), {}, {}, {}
    while todo:
        n = todo.pop()
        if n in seen: continue
        seen.add(n)
        with open(os.path.join(folder, n + '.py')) as f: tree = ast.parse(f.read())
        docs = {id(x.body[0].value) for x in ast.walk(tree) if isinstance(x, (ast.Module, ast.ClassDef, ast.FunctionDef)) and x.body and isinstance(x.body[0], ast.Expr)}
        k = sum(isinstance(x, ast.Constant) and isinstance(x.value, str) and id(x) not in docs and any(w in x.value for w in TRUE_FILES) and not x.value.startswith('--') for x in ast.walk(tree))
        if k: text[n] = k
        called = {}
        for x in ast.walk(tree):                                                  # a call comes before its function
            names = []
            if isinstance(x, ast.Call): called[id(x.func)] = x
            if isinstance(x, (ast.Attribute, ast.Name)):
                name, on = (x.attr, getattr(x.value, 'id', '')) if isinstance(x, ast.Attribute) else (x.id, ''); call = called.get(id(x))
                if name in READS and (isinstance(x, ast.Attribute) or name in BARE or call is not None) or (on, name) == ('subprocess', 'run'):
                    at = 1 if isinstance(x, ast.Name) or on in ('io', 'os', 'gzip', 'codecs') else 0                  # place of the mode in open(path, mode) and in path.open(mode)
                    mode = [] if call is None or name != 'open' else [a.value for a in call.args[at:at + 1] + [q.value for q in call.keywords if q.arg == 'mode'] if isinstance(a, ast.Constant) and isinstance(a.value, str)]
                    if not mode or '+' in mode[0] or mode[0][:1] not in ('w', 'a', 'x'): places[n] = places.get(n, 0) + 1
            if isinstance(x, ast.ImportFrom) and any(a.name in READS for a in x.names): places[n] = places.get(n, 0) + 1
            if isinstance(x, ast.ImportFrom) and (x.level == 1 and x.module is None or x.module == 'trimstack'): names = [(a.name, '*') for a in x.names]
            elif isinstance(x, ast.ImportFrom) and (x.level == 1 or (x.module or '').startswith('trimstack.')): names = [((x.module or '').split('.')[0 if x.level == 1 else 1], a.name) for a in x.names]
            elif isinstance(x, ast.Import):
                names = [(a.name.split('.')[1], '*') for a in x.names if a.name.startswith('trimstack.')]
                if any(a.name == 'trimstack' for a in x.names): places[n] = places.get(n, 0) + 1
            for m, what in names:
                if m in have:
                    todo.append(m)
                    if m == 'replay': taken.setdefault(n, []).append(what)
    return dict(true_files=text, replay=taken, places=dict(sorted(places.items())))


class Cont:
    """Stand-in for the insert continuation."""
    def __init__(self): self.insert, self.tick_hook, self.end, self.lines, self.h_timing_mark, self._pp, self._pp_trig = {}, None, [], [], '', None, 'trigger'
    def _finish(self, why): self.end.append(why)
    def log(self, *a): self.lines.append(' '.join(str(x) for x in a))


@unittest.skipIf(MODEL is None, 'TRIM_ROOT unset')
class StartOfTheRun(unittest.TestCase):
    CAND = dict(contacts=[dict(digit='thumb'), dict(digit='index')], T_part_hand=pose(4).tolist())

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory(); self.addCleanup(self.dir.cleanup); self.path = os.path.join(self.dir.name, 'stage1.npz')
        t = np.arange(30) * .01
        np.savez(self.path, t=t, q=np.zeros((30, 8)), joint_names=np.array(IC.PATH_JOINTS), stop_reached_t=.2, W=np.eye(4), base_ref_pos=np.zeros(3), base_ref_quat=np.array([1., 0, 0, 0]),
                 t_stand_s=39., t_part_s=39., W_spread_axis_mm=[2.] * 3, W_spread_axis_deg=[.3] * 3, B_spread_axis_mm=[1., 1., 2.], B_spread_axis_deg=[.2] * 3)
        with open(self.path, 'rb') as f:
            self.env = dict(TL.Start.GOOD, TRIM_RUN_B_CPUS=TL.Start.CPUS, NUMPY_MADVISE_HUGEPAGE='0', TRIM_TRANSFER_TICKS='141000', TRIM_RUN_B_ENTRY='entry', TRIM_RUN_B_ENTRY_SHA256='e' * 64, TRIM_RUN_B_STAGE1=self.path, TRIM_RUN_B_STAGE1_SHA256=hashlib.sha256(f.read()).hexdigest())

    def start(self, cont, calibration='calibration', slot='S15', sp=None, env=None, cand=None, fit=None, entry=None):
        from . import wrist_fit
        sp = sp or FakePlanner(); sp_load = sp if isinstance(sp, mock.Mock) else mock.Mock(return_value=sp)
        with mock.patch.object(RPL, '_load_sp', sp_load), mock.patch.object(wrist_fit, 'WristFit', fit or mock.Mock(return_value='fit')), \
                mock.patch.object(RPL, 'load_entry', entry or mock.Mock(return_value='entry')), mock.patch.object(RPL, 'make_planner', mock.Mock(return_value=('plan', 'correct'))) as self.planner:
            return RA.start(cont, MODEL, os.environ['TRIM_ROOT'], slot, None if calibration is None else dict(calibration=calibration), cand or self.CAND, (TL.KP, TL.KD), TL.LIM,
                            dict(self.env, **(env or {})))

    def test_complete(self):
        c = Cont(); live = self.start(c)
        self.assertEqual(c.end, [])
        self.assertTrue(c.insert['run_b'] is live and c.tick_hook == live.observe)
        self.assertEqual((live.conn.state, live.late, live.p['guard']), ('wait_gate', 'refuse', None))
        self.assertIsInstance(live.p['legs'], RP.PathLaw); self.assertIsInstance(live.p['stage1_check'], RA.StageOneCheck)
        text = ' '.join(c.lines)
        for x in ('development, path for one stand', self.env['TRIM_RUN_B_STAGE1_SHA256'][:16], RPL.PINNED_SHA256[:16], 'entry sha256 ' + 'e' * 16, 'late results: refuse', 'guard: NOT in the loop'):
            self.assertIn(x, text)

    def test_parts_are_connected_to_the_right_places(self):
        from . import wrist_fit_bg as WB
        c, model = Cont(), mock.Mock(return_value='fit'); live = self.start(c, fit=model)
        self.assertEqual(self.planner.call_args.kwargs['entry'], 'entry'); self.assertEqual(dict(self.planner.call_args.kwargs['slots']), dict(live.conn.flow.slots))      # one table of slots
        self.assertEqual((live.w_slot_s, live.c_slot_s), (1., {1: 1., 2: 1.})); self.assertEqual(live.waits, dict(picture_after_s=2.5, stop_picture_after_s=.8)); self.assertIn('2.500 s after the stop of the arm and at the earliest 0.800 s', ' '.join(c.lines))
        self.assertTrue(np.allclose(model.call_args.args[3] @ np.asarray(self.CAND['T_part_hand']), np.eye(4)))      # the wrist model starts from the part in the wrist frame, not from its inverse
        joint = [MODEL.joint(k).name for k in range(1, MODEL.njnt)]                       # order of the encoders
        self.assertEqual([joint[k] for k in live.p['arm_q']], list(IC.PATH_JOINTS)); self.assertEqual([joint[k] for k in live.p['arm_v']], list(IC.PATH_JOINTS))
        self.assertEqual([joint[k] for k in live.p['held_q']], ['waist_roll_joint'])
        self.assertEqual(live.p['takeover_late'](), ''); c.h_timing_mark = 'late'; self.assertEqual(live.p['takeover_late'](), 'late'); c.h_built_at, c.h_build_wall = 30.56, .21; self.assertEqual(live.p['takeover_law'](), (30.56, IC.H_BUILD_S, .21))

    def test_pressure_point_cannot_be_used(self):
        """Imported by the continuation, not called by run B, its own test is not part of the start check: every use raises, and an existing estimator refuses the start."""
        c = Cont(); self.start(c); self.assertEqual(c.end, [])
        for use in (lambda: c._pp_trig.update(1., []), lambda: c._pp_trig(), lambda: setattr(c._pp_trig, 't0', 1.)):
            with self.assertRaisesRegex(RuntimeError, 'pressure_point was used in run B'): use()
        c = Cont(); c._pp = object(); self.assertIsNone(self.start(c)); self.assertIn('the pressure point estimator exists', c.end[0]); self.assertNotIn('run_b', c.insert)
        from . import pressure_point as PP                                     # the real continuation: no estimator in the insert mode, and none can be asked for together with it
        with mock.patch.object(PP, 'PressureEstimator', side_effect=AssertionError('built')):
            real = IC.Continuation(None, MODEL, list(range(12)), None, (np.ones(8), np.ones(8)), np.ones(8), np.ones(12), None, insert=dict(arm_delay_s=2.)); self.assertIsNone(real._pp)
            with self.assertRaisesRegex(ValueError, 'exclusive with move'): IC.Continuation(None, MODEL, list(range(12)), None, (np.ones(8), np.ones(8)), np.ones(8), np.ones(12), None, insert=dict(arm_delay_s=2.), move=dict())
        # nothing else in the tree uses the module: only the continuation (and the module's own test)
        users = {p.name for p in Path(IC.__file__).resolve().parent.glob('*.py') if any(
            (isinstance(n, ast.ImportFrom) and ('pressure_point' in (n.module or '') or any(a.name == 'pressure_point' for a in n.names))) or (isinstance(n, ast.Import) and any('pressure_point' in a.name for a in n.names))
            for n in ast.walk(ast.parse(p.read_text())))}
        self.assertEqual(users - {'test_pressure_point.py', 'test_run_b_start.py'}, {'insert_cont.py'})

    def test_everything_missing_or_wrong_ends_the_run_at_once_by_name(self):
        refuse = mock.Mock(side_effect=RPL.RBF.PathRefusal('planner not released', 'sha256 x'))
        other = mock.Mock(side_effect=RPL.RBF.PathRefusal('library entry', 'sha256 x'))
        for kw, text in ((dict(entry=other), 'library entry'), (dict(calibration=None), 'no camera calibration'), (dict(slot='S14'), 'built for the part of S15'), (dict(sp=refuse), 'planner not released'),
                         (dict(cand=dict(self.CAND, contacts=[])), 'no known link'), (dict(fit=mock.Mock(side_effect=OSError('planted'))), 'OSError: planted'),
                         (dict(env=dict(TRIM_RUN_B_STAGE1_SHA256='0' * 64)), 'stage 1 file refused'), (dict(env=dict(TRIM_RUN_B_STAGE1_SHA256='')), 'stage 1 file refused'),
                         (dict(env=dict(TRIM_RUN_B_STAGE1='')), 'FileNotFoundError'), (dict(env=dict(TRIM_WRIST_FIT='0')), 'needs TRIM_WRIST_FIT=1'),
                         (dict(env=dict(TRIM_TRANSFER_TICKS='90000')), 'ends the simulation inside run B'), (dict(env=dict(TRIM_RUN_B_CPUS='9999')), 'process not pinned'), (dict(env=dict(NUMPY_MADVISE_HUGEPAGE='1')), 'needs NUMPY_MADVISE_HUGEPAGE=0'), (dict(env=dict(TRIM_RUN_B_CPUS='')), 'TRIM_RUN_B_CPUS must name'), (dict(env=dict(TRIM_RUN_B_PICTURE_AFTER_S='')), 'needs TRIM_RUN_B_PICTURE_AFTER_S'), (dict(env=dict(TRIM_RUN_B_STOP_PICTURE_AFTER_S='')), 'needs TRIM_RUN_B_STOP_PICTURE_AFTER_S'), (dict(env=dict(TRIM_INSERT_STATE='truth')), 'needs TRIM_INSERT_STATE=own')):
            c = Cont()
            self.assertIsNone(self.start(c, **kw), text)
            self.assertEqual(len(c.end), 1); self.assertTrue(c.end[0].startswith('FAILED: run B refused at start: ')); self.assertIn(text, c.end[0])
            self.assertTrue('run_b' not in c.insert and c.tick_hook is None, 'half a flow is left')

    def test_error_after_the_driver_is_set_leaves_nothing_behind(self):
        class Bad(Cont):
            def log(self, *a): raise OSError('planted')
        c = Bad(); self.assertIsNone(self.start(c))
        self.assertIn('OSError: planted', c.end[0]); self.assertTrue('run_b' not in c.insert and c.tick_hook is None)

    def test_empty_calibration(self):
        c = Cont()
        self.assertIsNone(RA.start(c, MODEL, ROOT, 'S15', dict(calibration=None), self.CAND, (TL.KP, TL.KD), TL.LIM, self.env))
        self.assertIn('no camera calibration', c.end[0])

    def test_policy_model_without_the_part(self):
        m = mock.Mock(wraps=MODEL); m.nq, m.nv = 57, 55
        c = Cont(); self.assertIsNone(RA.start(c, m, os.environ['TRIM_ROOT'], 'S15', dict(calibration='x'), self.CAND, (TL.KP, TL.KD), TL.LIM, self.env))
        self.assertIn('holds more than the robot (nq 57, nv 55)', c.end[0])

    def test_messages_of_the_engine_to_the_policy(self):
        """The engine sends sensor samples and the end mark, and the harness truth only when TRIM_INSERT_STATE is not own (start_rules demands own).
        The evaluation rows of run B (true part pose at named events) are in none of its messages."""
        with open(os.path.join(os.path.dirname(os.path.abspath(RA.__file__)), 'engine.py')) as f:
            tree = ast.parse(f.read())
        sent = [ast.unparse(n.args[0]) for n in ast.walk(tree) if isinstance(n, ast.Call) and ast.unparse(n.func) == 'a.send']
        truth = [x for x in sent if x.startswith("{'harness_truth'") or x.startswith('dict(harness_truth=')]
        self.assertEqual((sorted(x for x in sent if x not in truth), len(truth)), (['None', 'sample', 'terminal'], 1))
        make = [n for n in ast.walk(tree) if isinstance(n, ast.If) and any(isinstance(x, ast.FunctionDef) and x.name == 'insert_feed' for x in n.body)]
        self.assertEqual(len(make), 1); self.assertIn("os.environ.get('TRIM_INSERT_STATE', 'truth') != 'own'", ast.unparse(make[0].test))
        sample = [ast.unparse(n) for n in ast.walk(tree) if isinstance(n, ast.Assign) and any(ast.unparse(x) == 'sample' for x in n.targets)]
        self.assertTrue(sample and all('run_b' not in x and 'xpos' not in x and 'xmat' not in x and 'd.qpos[7:50]' in x for x in sample), sample)
        extra = [ast.unparse(n.value) for n in ast.walk(tree) if isinstance(n, ast.Assign) and any(ast.unparse(x) == 'wrist_kw' for x in n.targets)]
        self.assertEqual(sorted(extra), ['dict(wrist_depth=wd, wrist_frame_s=wfs)', '{}'])                 # the only extra fields: picture and time stamp
        picture = [ast.unparse(n.value) for n in ast.walk(tree) if isinstance(n, ast.Assign) and any('wd' in ast.unparse(x).replace('(', '').split(',') or ast.unparse(x) == 'wd' for x in n.targets)]
        self.assertEqual(sorted(picture), ["capture_depth(renderer, d, 'wrist_cam')", 'hold_noise(wd, dock_rng)'])

    def test_finger_force_stays_in_the_evaluation(self):
        """The contact forces of the digits are simulator truth. In the engine only four statements touch the evaluator: build, start, tick, final report into audit.json; its result goes nowhere else."""
        here = os.path.dirname(os.path.abspath(RA.__file__))
        with open(os.path.join(here, 'engine.py')) as f: tree = ast.parse(f.read())
        uses = [ast.unparse(n) for n in ast.walk(tree) if isinstance(n, ast.stmt) and not isinstance(n, (ast.FunctionDef, ast.If, ast.For, ast.While, ast.With, ast.Try, ast.ImportFrom)) and any(isinstance(x, ast.Name) and x.id == 'carry_eval' for x in ast.walk(n))]
        self.assertEqual(sorted(u.split('(')[0] for u in uses), ['carry_eval = CarryEval', 'carry_eval.start', 'carry_eval.tick', "outcome['carry'] = carry_eval.report"])
        for p in Path(here).glob('*.py'):                                      # nobody reads the value but the evaluator and the judge after the run
            if not p.name.startswith('test_') and p.name not in ('carry_eval.py', 'run_b_judge.py'):
                self.assertNotIn('digit_force', p.read_text(), p.name)

    def test_no_part_of_the_live_run_reads_true_states(self):
        """See LIVE_USES. A difference is no style question: look at the new place, and only when it reads no true state of a run, write the new number."""
        self.assertEqual(file_uses(os.path.dirname(os.path.abspath(RA.__file__))), LIVE_USES)

    def test_planted_reading_of_true_states_is_found(self):
        here = os.path.dirname(os.path.abspath(RA.__file__)); view = '                        from .replay import view\n'; save = "np.savez_compressed(folder/'trajectory.npz'"
        plants = [('engine.py', view, view.replace('view', 'view, render')), ('engine.py', view, '                        from . import replay\n'), ('run_b_flow.py', None, '\nfrom .replay import view\n'),
                  ('engine.py', save, "old=np.load(folder/'trajectory.npz') if 0 else None;" + save)]
        plants += [('run_b_rest.py', None, '\n%s\n' % x) for x in (
            "def peek(f): return np.load(f + '/trajectory.npz')", "def peek(f): return np.load(f + '/%s.npz' % 'trajectory')", "def peek(f): return open(f + '/trajectory.npz ' [:-1], 'rb')", "def peek(d): return [np.load(f) for f in d.glob('*.npz')]",
            "def peek(d): return next(d.glob('traj*'))", "rd = np.load", "from numpy import load as L", "def peek(d): return list(map(np.load, d))", "import zipfile\ndef peek(f): return zipfile.ZipFile(f)", "def peek(): return open('w')", "def peek(p): return p.open('r')",
            "import subprocess\ndef peek(f): return subprocess.run(['cat', f])", "import shutil\ndef peek(f): return shutil.copyfile(f, 'x')", "import cv2\ndef peek(f): return cv2.imread(f)", "from multiprocessing.shared_memory import SharedMemory", "def peek(): return np.load(os.environ['TRIM_HOLD_TRAJ'])", "def peek(f): return np.load(f + '/tick_truth.npz')", "def peek(f): return np.load(f + '/evaluation.npz')", "def peek(f): return np.load(f + '/' + 'traj' + 'ectory.npz')",
            "import importlib\ndef peek(f): return importlib.import_module('trimstack.replay').render(f)", "import trimstack\ndef peek(f): return trimstack.replay.render(f)", "def peek(f): return open(f, 'r+b')")]
        for name, old, new in plants:
            with self.subTest(plant=new.strip()), tempfile.TemporaryDirectory() as folder:
                for p in Path(here).glob('*.py'):
                    if p.name != name: os.symlink(p, os.path.join(folder, p.name))
                text = Path(here, name).read_text()
                if old is not None: self.assertEqual(text.count(old), 1)
                new = text + new if old is None else text.replace(old, new); compile(new, name, 'exec'); Path(folder, name).write_text(new)
                self.assertNotEqual(file_uses(folder), LIVE_USES)

    def test_placing_path_of_the_carry_ends_the_run(self):
        """The walks run with TRIM_TRANSFER_PLACE=1. The real control tick with the stage 'docked': without run B the placing starts, in a run B the run ends by
        name in the same tick with the last command, and nothing of the placing is called."""
        from types import SimpleNamespace as NS
        from . import carry as CA
        last = np.arange(43.) * .1
        def tick(run_b, stage='docked', state={}):
            c = CA.Carry.__new__(CA.Carry); ends = []; obs = NS(t=50., gyro=np.zeros(3), accel=np.zeros(3), joints=np.zeros(43), rates=np.zeros(43), depth=None, wrist_depth=None)
            cont = NS(state='insert', reason='', arm_ids=np.arange(8), insert={}, wrist_request=False, tick_hook=None, update=mock.Mock(return_value=(None, None, '')), record_tick=mock.Mock())
            def finish(why): ends.append(why); cont.reason, cont.state = why, 'done'
            cont._finish = finish; cont.fail = lambda why: finish(why)
            nav = NS(stage=stage, dest=None, results=[], plan=[], act=None, skill=NS(job=NS(targetq=np.zeros(43)), p=np.zeros(3), heading=0.), step=lambda *a: (np.zeros(43), {}))
            c.__dict__.update(ticks=0, dock_inhand=None, dock_done=False, dock_wait=0, imu=np.array([1., 0., 0., 0.]), t_imu=50., nav=nav, t_posture=1., t_hold=0., phase='walk', plan=None, posture={}, events=[], grip=None,
                              hand_trace=None, left_hold=None, _left=None, place=None, place_status=None, level_gate=None, _hook_stand=False, _leg_ids=np.arange(12), _legs=np.zeros(12), _cont=cont, _last_tau=last.copy(),
                              _last_legs=last[:12], idx=np.arange(20, 43), target=np.zeros(43), ff=np.zeros(43), _ref_ids=set(), left_ids=range(15, 22), pick=NS(arm=NS(order=np.arange(43), kp=np.ones(43), kd=np.ones(43), limit=np.full(43, 9.)), grip_effort=0.),
                              tick_log=[], dest_log=[], dock_est=None, _place_reason=mock.Mock(return_value=''), _place_law=mock.Mock(return_value=np.zeros(43)))
            c.__dict__.update(state)
            if run_b: c._run_b = True; c.m = MODEL; c.hand_idx = np.arange(36, 43)
            with mock.patch.object(CA, 'TRANSFER_PLACE', True):
                return c, c.tick(obs), ends
        c, _, ends = tick(False); self.assertTrue(c._place_reason.called); self.assertEqual(ends, [])                 # the danger is real
        for stage, state, why in (('docked', {}, "navigation is in the stage 'docked'"), ('done', dict(place=NS(done=False)), 'self.place is set'), ('done', dict(level_gate=NS()), 'self.level_gate is set'),
                                  ('done', dict(_left=dict(t0=1., a0=np.zeros(7), a1=np.zeros(7))), 'self._left is set'), ('done', dict(_base_gate=NS()), 'self._base_gate is set'), ('done', dict(place_status={}), 'self.place_status is set'),
                                  ('done', dict(_hook_stand=True), 'its stand has started')):
            c, out, ends = tick(True, stage, state)
            self.assertEqual(len(ends), 1); self.assertIn('FAILED: run B stopped: the placing path of the carry has started (%s) at 50.000 s' % why, ends[0])
            self.assertTrue(np.array_equal(out[0], last)); self.assertEqual((c.done, out[3]), (True, ends[0])); self.assertFalse(c._place_reason.called or c._place_law.called or c._cont.update.called)
        c, out, ends = tick(True, 'done'); self.assertEqual(ends, []); self.assertTrue(c._cont.update.called)          # and a run B without the placing goes on
        c._run_b, c.nav.stage = True, 'docked'
        with mock.patch.object(CA, 'TRANSFER_PLACE', True):
            self.assertFalse(CA.Carry._place_active(c)); c._run_b = False; self.assertTrue(CA.Carry._place_active(c))

    def test_old_part_pose_estimate_is_not_computed(self):
        """At the feet gate the carry gets the wrist picture and made an estimate of its own from it, whose computing time (12 to 18 s) nothing judged. In a
        run B it is not computed: the engine gets a refused one, and the H law of the take-over uses the library value."""
        from types import SimpleNamespace as NS
        from . import carry as CA, inhand, insert_cont as IC, policy as PO
        est, grip = np.eye(4), np.eye(4); est[0, 3], grip[0, 3] = .3, .1; good = dict(ok=True, T_wrist_part=est, reason='accepted')
        for run_b in (False, True):
            for selection in (None, '4l'):
                c = CA.Carry.__new__(CA.Carry); c.__dict__.update(pick=NS(candidate=dict(T_part_hand=grip.tolist())), dock_inhand=dict(calibration={}), root='x', slot='S15', t_hold=0., events=[], inhand_est=None, dock_done=False, _own_ff=object(), m=None)
                if run_b: c._run_b = True
                obs = NS(t=31., wrist_frame_s=30.95, wrist_depth=np.zeros((2, 2)), joints=np.zeros(43))
                with mock.patch.object(CA, 'DOCK_SELECTION', selection), mock.patch.object(inhand, 'estimate_in_hand', return_value=good) as a, mock.patch.object(inhand, 'consistent_estimate', return_value=good) as b, \
                     mock.patch.object(PO, 'cad_path', return_value='y'), mock.patch.object(IC, 'own_pelvis', return_value=(np.zeros(3), np.array([1., 0., 0., 0.]))):
                    c._dock_in_hand(obs); W = c._own_state(31., np.zeros(43), None)[0]
                self.assertEqual(a.call_count + b.call_count, 0 if run_b else 1); self.assertTrue(c.dock_done)
                self.assertEqual((c.dock_pending['ok'], c.dock_pending['T_wrist_part'] is None), (not run_b, run_b)); self.assertAlmostEqual(W[0, 3], -.1 if run_b else .3)
        self.assertIn('not computed: run B has its own estimate', c.dock_pending['reason']); self.assertIn('library prior', c._own_w_src)

    def test_launch_check(self):
        from . import launch_check
        env = dict(self.env, TRIM_TRANSIT_TEST='1', TRIM_TRANSIT_NOBACK='1', TRIM_LEFT_FOLD='1', TRIM_INSERT_STAND_S='130', TRIM_TRANSFER_TICKS='141000')
        def text(env, sp=mock.Mock(return_value=None), entry=mock.Mock()):
            with mock.patch.object(RPL, '_load_sp', sp), mock.patch.object(RPL, 'load_entry', entry):
                return ' | '.join(x for tag, x in launch_check.check(env) if tag == 'REFUSED')
        self.assertNotRegex(text(env), 'run B switch|stand time')
        self.assertIn('TRIM_RUN_B_STOP_PICTURE_AFTER_S must be', text(dict(env, TRIM_RUN_B_STOP_PICTURE_AFTER_S='1.6')))
        self.assertIn('stage 1 file refused', text(dict(env, TRIM_RUN_B_STAGE1_SHA256='0' * 64)))
        self.assertIn('planner not released', text(env, mock.Mock(side_effect=RPL.RBF.PathRefusal('planner not released', 'x'))))
        self.assertIn('library entry', text(env, entry=mock.Mock(side_effect=RPL.RBF.PathRefusal('library entry', 'x'))))
        self.assertIn('TRIM_TRANSFER_TICKS (140999) ends the simulation inside run B; at least 141000', text(dict(env, TRIM_TRANSFER_TICKS='140999')))
        self.assertIn('TRIM_TRANSFER_TICKS (90000)', text({k: v for k, v in env.items() if k != 'TRIM_TRANSFER_TICKS'}))
        self.assertIn(('PASS', 'older part pose estimate not computed (carry.py)'), launch_check.check(env)); self.assertNotIn('older part pose', str(launch_check.check(dict(env, TRIM_RUN_B='rest'))))
        from . import carry as CA
        for bad in (dict(side_effect=TypeError('planted')), dict(return_value=dict(ok=True, T_wrist_part=np.eye(4), reason='accepted')), dict(return_value=dict(ok=False, T_wrist_part=None, reason='ambiguous'))):
            with mock.patch.object(CA.Carry, '_dock_in_hand_call', **bad):
                self.assertIn('the older part pose estimate of the carry would be computed', text(env))


if __name__ == '__main__':
    unittest.main()
