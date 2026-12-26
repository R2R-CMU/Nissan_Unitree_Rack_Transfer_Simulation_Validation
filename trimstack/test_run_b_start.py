"""Start of run B (TRIM_RUN_B=1): everything missing or wrong ends the insert run at once by name, before the walk; the launch check says the same
without a simulation. Wrist model and planner are stand-ins here; the real ones are built in the offline replay of a recorded run.
Needs TRIM_ROOT. Run: python -B -m trimstack.test_run_b_start"""
import ast
import contextlib
import hashlib
import io
import json
import os
import re
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from . import insert_cont as IC
from . import run_b_assembly as RA
from . import run_b_live as RL
from . import run_b_parts as RP
from . import run_b_planner as RPL
from . import run_record
from .motion import _model
from .test_run_b_assembly import GRIP, FakePlanner
from . import grip_moved, test_run_b_live as TL

ROOT = os.environ.get('TRIM_ROOT')
MODEL = _model(Path(ROOT)) if ROOT else None                  # the model of the policy: robot and floor, no part


LIVE_START = ('recipe_run', 'policy', 'engine', 'run_b_assembly', 'insert_cont')      # the programs of a live run and the parts that run B adds
TRUE_FILES = ('trajectory', 'tick_truth', 'evaluation.npz', '_truth.json')          # records of true states: engine.py writes them, for the evaluation after the run
READS = set('load open read_text read_bytes loadtxt genfromtxt fromfile memmap from_xml_path from_binary_path fdopen glob iglob rglob listdir scandir walk iterdir import_module __import__ eval exec spec_from_file_location ZipFile NpzFile copyfile imread SharedMemory check_output Popen system FileIO open_code getline getlines run_path run_module popen getoutput getstatusoutput fromregex read_csv read_table read_pickle copytree'.split())
PAIRS = {('subprocess', 'run'), ('subprocess', 'call'), ('subprocess', 'check_call'), ('shutil', 'copy'), ('shutil', 'copy2'), ('shutil', 'move'), ('fileinput', 'input'), ('mmap', 'mmap')}      # readers whose name alone means nothing
BARE = ('open', 'eval', 'exec', '__import__')      # built in, no import needed
LIVE_USES = dict(
    true_files=dict(engine=11, replay=3),            # engine.py: writes them, 11 calls; replay.py: film after the run
    replay={'engine': ['view']},                     # the picture of the station
    places=dict(arm_fk=9, armhold_law=1, carry=8, char_eval=1, engine=10, grasp_bench=7, grasps=4, inhand_calibration=1, inhand_study=4, insert_arm=2,
                insert_cont=2, insert_plan=5, job=4, motion=3, navigation=4, reach_pair_order=2, recipe=1, recipe_run=7, replay=7, run_b_live=4, run_b_parts=2,
                run_b_planner=7, run_record=7, sensor_contract=4, sensor_variants=2, standhold=1, start_tag=2, tablelaw=1, unloaded=2, unloaded_dock=2,
                vision=3, window_band=3, wrist_fit_bg=1))
# what each live module imports from outside the package; a new name needs a look at what is read with it
LIVE_IMPORTS = {x.split(': ')[0]: x.split(': ')[1] for x in '''
approach: mujoco numpy os pathlib types; approach_align: mujoco numpy; arm_fk: json mujoco os re; armhold_law: mujoco numpy os time;
carry: hashlib importlib json math mujoco numpy os pickle scipy.spatial.transform; carry_eval: mujoco numpy os scipy.spatial.transform; carry_plan: mujoco numpy pathlib scipy.optimize;
char_eval: json math mujoco numpy os pathlib scipy.spatial.transform; char_mission: itertools numpy os; char_schedule: os; crouch: dataclasses mujoco numpy sim_kitting.fullstack; dock_seq: math;
engine: argparse build cv2 hashlib json mujoco multiprocessing numpy os pathlib re scipy.spatial scipy.spatial.transform sim_kitting.fullstack.warp_backend subprocess sys tempfile time;
foot_flat: mujoco numpy; grasp_bench: collections hashlib json mujoco numpy pathlib scipy.spatial.transform xml.etree.ElementTree;
grasp_ingest: json numpy pathlib re scipy.spatial trimesh xml.etree.ElementTree; grasps: argparse collections hashlib json mujoco numpy pathlib re scipy.spatial trimesh.triangles; grip: numpy; grip_moved: numpy scipy.spatial; grip_watch: numpy;
hand_audit: numpy; handeye: cv2 numpy scipy.spatial.transform; handeye_sim: cv2 numpy scipy.spatial.transform; inhand: functools mujoco numpy pathlib scipy.spatial scipy.spatial.transform;
inhand_calibration: json math numpy pathlib scipy.spatial.transform sys; inhand_filter: collections numpy; inhand_study: argparse concurrent.futures json os pathlib re shutil subprocess sys;
insert_arm: mujoco numpy os scipy.spatial.transform threading; insert_cont: concurrent.futures hashlib json mujoco numpy os scipy.spatial.transform time;
insert_plan: copy json mujoco numpy os pathlib scipy.spatial scipy.spatial.transform time; job: copy datetime hashlib json os pathlib subprocess tempfile; left_fold: json mujoco numpy os;
left_rest: json math mujoco numpy os; legload: collections mujoco numpy; locomotion: json mujoco numpy os pathlib types; motion: functools json mujoco numpy os pathlib scipy.spatial time;
navigation: argparse collections hashlib json math mujoco multiprocessing numpy os pathlib time; place_base_gate: math os; policy: dataclasses mujoco numpy os pathlib;
pressure_point: mujoco numpy scipy.spatial scipy.spatial.transform; rack_fit: mujoco numpy pathlib scipy.spatial.transform time; reach_pair_order: json math numpy os; recipe: json pathlib;
recipe_run: argparse hashlib json os pathlib subprocess sys; replay: argparse mujoco numpy os pathlib subprocess sys time; rest_feet: math mujoco numpy; rest_pose: math mujoco numpy os time;
run_b_assembly: copy mujoco numpy os scipy.spatial.transform; run_b_flow: math os; run_b_live: json numpy os re time; run_b_parts: hashlib io mujoco numpy scipy.spatial.transform;
run_b_planner: hashlib io math numpy pathlib sys time types; run_b_rack: numpy scipy.spatial.transform time; run_b_rest: numpy os; run_b_wrist: hashlib numpy os re;
run_record: hashlib json os pathlib sys; sensor_contract: math numpy pathlib shutil xml.etree.ElementTree; sensor_variants: numpy os pathlib xml.etree.ElementTree;
standhold: mujoco numpy os scipy.spatial.transform; standlqr: mujoco numpy scipy.linalg scipy.optimize scipy.spatial; start_tag: cv2 mujoco numpy os pathlib xml.etree.ElementTree;
tablelaw: mujoco multiprocessing numpy scipy.spatial.transform; transfer_place: mujoco numpy os scipy.spatial.transform;
unloaded: argparse json mujoco multiprocessing numpy pathlib sim_kitting.fullstack sim_kitting.fullstack.sonic_rack time types;
unloaded_dock: argparse json mujoco multiprocessing numpy pathlib time types unloaded vision; vision: cv2 functools json mujoco numpy pathlib scipy.spatial scipy.spatial.transform time;
waist_law: mujoco numpy os; window_band: json os; wrist_fit: numpy os pathlib scipy.spatial scipy.spatial.transform; wrist_fit_bg: numpy time'''.strip().replace('\n', ' ').split('; ')}
# places that read a file, search a folder or execute something, per module. All were read one by one: none of them reads a record of true states, except replay.render (film)

# The driver itself gets no number but a list: every place of run_b_live.py that reads, with its function and its path as it stands in the code. The path must be a literal or begin with the literal /proc/self/ (this
# process, as the kernel sees it); a path from a variable stands as None and is never allowed. A new place, or another path at an old place, needs its own look and its own line here.
DRIVER_PLACES = [('cpu_waited', 'listdir', "'/proc/self/task'"), ('cpu_waited', 'open', "'/proc/self/task/%s/schedstat' % n"), ('free_gb', 'open', "'/proc/meminfo'"), ('placing_started', 'getattr', 'carry, k')]


def is_place(x, called):
    """One node of the code: does it name one of READS or PAIRS (called or passed on), or getattr with such a name or with one that is no literal? open() for writing does not count."""
    if not isinstance(x, (ast.Attribute, ast.Name)): return False
    if isinstance(x, ast.Name) and x.id == 'getattr':
        call = called.get(id(x)); what = call.args[1] if call is not None and len(call.args) > 1 else None
        return not isinstance(what, ast.Constant) or what.value in READS or what.value in {n for _, n in PAIRS}
    name, on = (x.attr, getattr(x.value, 'id', '')) if isinstance(x, ast.Attribute) else (x.id, ''); call = called.get(id(x))
    if not (name in READS and (isinstance(x, ast.Attribute) or name in BARE or call is not None) or (on, name) in PAIRS): return False
    at = 1 if isinstance(x, ast.Name) or on in ('io', 'os', 'gzip', 'codecs') else 0                  # place of the mode in open(path, mode) and in path.open(mode)
    mode = [] if call is None or name != 'open' else [a.value for a in call.args[at:at + 1] + [q.value for q in call.keywords if q.arg == 'mode'] if isinstance(a, ast.Constant) and isinstance(a.value, str)]
    return not mode or '+' in mode[0] or mode[0][:1] not in ('w', 'a', 'x')


def places_of(source):
    """[(function, reader, path as in the code or None)] of one module, sorted; an import of a reader or of the bare package is a place too."""
    tree = ast.parse(source); called = {id(x.func): x for x in ast.walk(tree) if isinstance(x, ast.Call)}; out = []
    def path(call):
        if call is None or not call.args: return None
        a = call.args[0]; text = a if isinstance(a, ast.Constant) else a.left if isinstance(a, ast.BinOp) and isinstance(a.op, ast.Mod) else None
        if not isinstance(text, ast.Constant) or not isinstance(text.value, str) or (text is not a and not text.value.startswith('/proc/self/')) or '..' in text.value: return None
        return ast.unparse(a)
    def visit(node, where):
        for x in ast.iter_child_nodes(node):
            if is_place(x, called):
                name, call = x.attr if isinstance(x, ast.Attribute) else x.id, called.get(id(x)); out.append((where, name, path(call) if name != 'getattr' or call is None else ', '.join(ast.unparse(a) for a in call.args[:2])))
            if isinstance(x, (ast.Import, ast.ImportFrom)) and any(a.name in READS or a.name == 'trimstack' or (getattr(x, 'module', None), a.name) in PAIRS for a in x.names): out.append((where, 'import', None))
            visit(x, (where + '.' if where else '') + x.name if isinstance(x, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) else where)
    visit(tree, ''); return sorted(out, key=str)


def file_uses(folder):
    """Follows every import (also those inside functions) from LIVE_START. true_files: module -> number of texts in the code that contain a name of TRUE_FILES (without program options),
    replay: who takes what from replay.py, places: module -> number of places that name one of READS (called or passed on), subprocess.run or import the bare package; open() for writing does not
    count. Descriptions do not count. A new place in any live module changes the table and has to be looked at, whatever its file is called. imports: what each module imports from outside the package (LIVE_IMPORTS).
    Limits, not found: a reader that is not in READS or PAIRS of a module that is imported already, code outside the package, and an existing place that gets another path from a setting (the start script sets these paths; stage 1, entry and
    planner are read with their sha256)."""
    have, todo, seen, text, taken, places, imports = {f[:-3] for f in os.listdir(folder) if f.endswith('.py')}, list(LIVE_START), set(), {}, {}, {}, {}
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
            if is_place(x, called): places[n] = places.get(n, 0) + 1
            if isinstance(x, ast.ImportFrom) and any(a.name in READS or (x.module, a.name) in PAIRS for a in x.names): places[n] = places.get(n, 0) + 1
            outside = [a.name + (' as ' + a.asname if a.asname and a.name in {m for m, _ in PAIRS} else '') for a in x.names] if isinstance(x, ast.Import) else [x.module] if isinstance(x, ast.ImportFrom) and x.level == 0 else []
            for m in outside:
                if m.split('.')[0] != 'trimstack': imports.setdefault(n, set()).add(m)
            if isinstance(x, ast.ImportFrom) and (x.level == 1 and x.module is None or x.module == 'trimstack'): names = [(a.name, '*') for a in x.names]
            elif isinstance(x, ast.ImportFrom) and (x.level == 1 or (x.module or '').startswith('trimstack.')): names = [((x.module or '').split('.')[0 if x.level == 1 else 1], a.name) for a in x.names]
            elif isinstance(x, ast.Import):
                names = [(a.name.split('.')[1], '*') for a in x.names if a.name.startswith('trimstack.')]
                if any(a.name == 'trimstack' for a in x.names): places[n] = places.get(n, 0) + 1
            for m, what in names:
                if m in have:
                    todo.append(m)
                    if m == 'replay': taken.setdefault(n, []).append(what)
    return dict(true_files=text, replay=taken, places=dict(sorted(places.items())), imports={n: ' '.join(sorted(v)) for n, v in sorted(imports.items())})


class Cont:
    """Stand-in for the insert continuation."""
    def __init__(self): self.insert, self.tick_hook, self.end, self.lines, self.h_timing_mark, self._pp, self._pp_trig = {}, None, [], [], '', None, 'trigger'
    def _finish(self, why): self.end.append(why)
    def log(self, *a): self.lines.append(' '.join(str(x) for x in a))


@unittest.skipIf(MODEL is None, 'TRIM_ROOT unset')
class StartOfTheRun(unittest.TestCase):
    CAND = GRIP

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory(); self.addCleanup(self.dir.cleanup); self.path = os.path.join(self.dir.name, 'stage1.npz')
        t = np.arange(30) * .01
        np.savez(self.path, t=t, q=np.zeros((30, 8)), joint_names=np.array(IC.PATH_JOINTS), stop_reached_t=.2, W=np.eye(4), base_ref_pos=np.zeros(3), base_ref_quat=np.array([1., 0, 0, 0]),
                 t_stand_s=39., t_part_s=39., W_spread_axis_mm=[2.] * 3, W_spread_axis_deg=[.3] * 3, B_spread_axis_mm=[1., 1., 2.], B_spread_axis_deg=[.2] * 3)
        with open(self.path, 'rb') as f:
            self.env = dict(TL.Start.GOOD, TRIM_RUN_B_CPUS=TL.Start.CPUS, NUMPY_MADVISE_HUGEPAGE='0', TRIM_TRANSFER_TICKS='141000', TRIM_RUN_B_ENTRY='entry', TRIM_RUN_B_ENTRY_SHA256='e' * 64, TRIM_RUN_B_STAGE1=self.path, TRIM_RUN_B_STAGE1_SHA256=hashlib.sha256(f.read()).hexdigest())

    def start(self, cont, calibration='calibration', slot='S15', sp=None, env=None, cand=None, fit=None, entry=None, **more):
        from . import wrist_fit
        sp = sp or FakePlanner(); sp_load = sp if isinstance(sp, mock.Mock) else mock.Mock(return_value=sp)
        with mock.patch.object(RPL, '_load_sp', sp_load), mock.patch.object(wrist_fit, 'WristFit', fit or mock.Mock(return_value='fit')), \
                mock.patch.object(RPL, 'load_entry', entry or mock.Mock(return_value='entry')) as self.entry, mock.patch.object(RPL, 'make_planner', mock.Mock(return_value=('plan', 'correct'))) as self.planner:
            return RA.start(cont, MODEL, os.environ['TRIM_ROOT'], slot, None if calibration is None else dict(calibration=calibration), cand or self.CAND, (TL.KP, TL.KD), TL.LIM,
                            dict(self.env, **(env or {})), **more)

    LEGS = dict(TRIM_RUN_B_REST_HEIGHT='legs', TRIM_RUN_B_REST_STILL='1')
    LOWEST_A = ((dict(TRIM_RUN_B_DRIFT_A_MM='2.4'), 'at least 2.5 mm with the fixed pelvis height'), (dict(TRIM_RUN_B_DRIFT_A_MM='2.5'), ''), (dict(LEGS, TRIM_RUN_B_DRIFT_A_MM='1.4'), 'at least 1.5 mm with the pelvis height from the legs'),
                (dict(LEGS, TRIM_RUN_B_DRIFT_A_MM='1.5'), ''), (dict(TRIM_RUN_B_DRIFT_A_MM='2.4', TRIM_RUN_B_REST_STILL='1'), 'at least 2.5 mm with the fixed pelvis height'), (dict(LEGS, TRIM_RUN_B_REST_STILL='0', TRIM_RUN_B_DRIFT_A_MM='2.5'), 'needs TRIM_RUN_B_REST_STILL=1'))

    def test_lowest_a_at_the_start_of_the_run(self):
        for more, why in self.LOWEST_A:
            with self.subTest(more):
                c = Cont(); live = self.start(c, env=more)
                if why: self.assertIsNone(live); self.assertIn(why, c.end[0]); self.assertTrue('run_b' not in c.insert and c.tick_hook is None)
                else: self.assertEqual(c.end, []); self.assertTrue(live.p['check_a']); self.assertEqual(live.p['rest_rules'], RL.rest_rules(more)); self.assertEqual(live.conn.flow.rest_ticks, 5102 if 'TRIM_RUN_B_REST_STILL' in more else 4000)      # one slot and two ticks longer than the measurement

    def test_turn_of_the_setting_reaches_the_row_check_and_the_log(self):
        """The turn of the setting, not a fixed one. Numbers from simulator truth do not start the run; only a call that names their kind can use them (replays)."""
        from .run_b_old_runs import OLD_KINDS, UP_TO_F1
        for env, more in ({}, {}), (dict(TRIM_RUN_B_TURN='0,0,1;0.1,0,0;3,7;0.001'), {}), (UP_TO_F1, dict(turn_kinds=OLD_KINDS)):
            with self.subTest(env):
                c = Cont(); live = self.start(c, env=env, **more); self.assertEqual(c.end, []); want = RL.turn_rule(dict(self.env, **env), OLD_KINDS); self.assertEqual(live.p['stage1_check'].turn, want); self.assertEqual(live.summary()['turn'], want)
        c = Cont(); self.assertIsNone(self.start(c, env=UP_TO_F1)); self.assertIn('TRIM_RUN_B_TURN_SOURCE must be own_pictures, a colon', c.end[0]); self.assertTrue('run_b' not in c.insert and c.tick_hook is None)

    def test_late_picture_of_the_setting_reaches_the_driver_and_the_log(self):
        for v, want in (('off', None), ('1.5;4,3', dict(check_s=1.5, shift_mm=4., turn_deg=3.))):
            with self.subTest(v): c = Cont(); live = self.start(c, env=dict(TRIM_RUN_B_LATE_PICTURE=v)); self.assertEqual(c.end, []); self.assertEqual(live.p['late_picture'], want); self.assertEqual(live.summary()['late_picture']['setting'], want or 'off')

    def test_limits_of_the_rack_check_reach_check_and_driver(self):
        from . import run_b_rack
        fit = types.SimpleNamespace(root=os.environ['TRIM_ROOT'])                # all that the rack fit needs of the hand fit at its start
        for v, limits in (('off', None), ('log', None), ('refuse:2.0,1.8;2.9,2.0,2.8;4.5,1.7', dict(side_mm=[2., 1.8], shelf_mm=[2.9, 2.], shelf_less_mm=2.8, depth_mm=4.5, hand_mm=1.7))):
            with self.subTest(v):
                c = Cont(); live = self.start(c, env=dict(TRIM_RUN_B_RACK_CHECK=v), fit=mock.Mock(return_value=fit)); self.assertEqual(c.end, []); check = live.p['rack_check']; self.assertEqual(live.rack_refuses, limits is not None); self.assertEqual(live.summary()['rack_check']['setting'], v)
                if v == 'off': self.assertIsNone(check)
                else: self.assertIsInstance(check, run_b_rack.RackCheck); self.assertEqual(check.limits, limits); self.assertIs(check.fit, fit); self.assertIs(check.rack.est, fit); self.assertTrue(check.rack.names)      # the same hand fit in both, and a real rack

    def test_slot_before_stage_1_reaches_the_driver(self):
        for v, want in (('1.5,1.0,6.0', 6.), ('1.5,1.0,7.0', 7.)): c = Cont(); live = self.start(c, env=dict(TRIM_RUN_B_SLOTS_S=v)); self.assertEqual(c.end, []); self.assertEqual((live.before_s, live.summary()['before_stage1_s']), (dict.fromkeys(('plan', 'check', 'law'), want), want))
        c = Cont(); self.assertIsNone(self.start(c, env=dict(TRIM_RUN_B_SLOTS_S='1.5,1.0,3.8'))); self.assertIn('3.800 s before stage 1 do not hold', c.end[0])

    def test_movement_in_the_hand_is_off_unless_named(self):
        """The switch reaches the driver; its geometry is made with the links of this grip and only when it is asked for."""
        for env, want in (({}, ''), (dict(TRIM_RUN_B_GRIP_MOVED='print'), 'print'), (dict(TRIM_RUN_B_GRIP_MOVED='refuse'), 'refuse')):
            with self.subTest(env):
                sp = FakePlanner(); sp.Geometry = mock.Mock(side_effect=sp.Geometry); c = Cont(); live = self.start(c, sp=sp, env=env); self.assertEqual(c.end, []); self.assertEqual(live.p['moved_rule'], want); before = sp.Geometry.call_count
                self.assertEqual((live.summary().get('grip_moved') or {}).get('setting', ''), want)
                with mock.patch.object(grip_moved, 'MovedInTheHand', side_effect=lambda sp_, geo: ('made', sp_, geo)) as made: got = live.p['moved'](); self.assertIs(live.p['moved'](), got)
                self.assertEqual((made.call_count, got[1] is sp, sp.Geometry.call_count), (1, True, before + 1)); self.assertEqual(sp.Geometry.call_args_list[-1].args[1], sp.Geometry.call_args_list[0].args[1])
        c = Cont(); self.assertIsNone(self.start(c, env=dict(TRIM_RUN_B_GRIP_MOVED='yes'))); self.assertIn('TRIM_RUN_B_GRIP_MOVED must be print, refuse or unset', c.end[0])

    def test_times_of_the_parts_are_off_unless_named(self):
        for env, want in (({}, False), (dict(TRIM_RUN_B_PART_TIMES='1'), True)):
            with self.subTest(env): c = Cont(); live = self.start(c, env=env); self.assertEqual(c.end, []); self.assertIs(live.p['part_times'], want); self.assertEqual('part_times' in live.summary(), want)

    def test_edge_window_is_the_one_of_the_program(self):
        """The word of the setting and the window that this program has read have to be the same, otherwise there is no start; the log names both."""
        rest_pose = RL.rest_pose; name = 'TRIM_REST_EDGE_WINDOW'
        for env, used in (({}, 'floor'), ({name: 'floor'}, 'floor'), ({name: 'pelvis'}, 'pelvis')):
            with self.subTest(env), mock.patch.object(rest_pose, 'EDGE_WINDOW', used): c = Cont(); live = self.start(c, env=env); self.assertEqual(c.end, []); self.assertEqual(live.summary()['edge_window'], dict(setting=used, used=used)); self.assertEqual(RL.edge_window_logged(live.summary()), used)
        self.assertEqual(live.p['edge_window'], 'pelvis'); self.assertEqual(live.summary()['edge_window'], dict(setting='pelvis', used='floor')); self.assertEqual(live.summary()['rest_bound'], None)      # outside the block the program has floor again: the log names what the program has, not the setting twice
        live.record = dict(x=0., err_bound=dict(x=.0139, basis='words')); self.assertEqual(live.summary()['rest_bound'], dict(x=.0139, basis='words'))
        for env, used in (({}, 'pelvis'), ({name: 'floor'}, 'pelvis'), ({name: 'pelvis'}, 'floor')):
            with self.subTest(env, used=used), mock.patch.object(rest_pose, 'EDGE_WINDOW', used): c = Cont(); self.assertIsNone(self.start(c, env=env)); self.assertIn('in the settings of the start, but this program has read %s when it was loaded' % used, c.end[0])

    def test_leg_forces_reach_the_law(self):
        """The word of the setting reaches the driver (for the log) and the leg law; a wrong one ends the start by name."""
        for env, want in (({}, 'off'), (dict(TRIM_LEG_FORCES='off'), 'off'), (dict(TRIM_LEG_FORCES='stage1'), 'stage1'), (dict(TRIM_LEG_FORCES='all'), 'all')):
            with self.subTest(env): c = Cont(); live = self.start(c, env=env); self.assertEqual(c.end, []); self.assertEqual((live.p['leg_forces'], live.p['legs'].forces, live.summary()['leg_forces'], live.summary()['leg_law']['forces']), (want,) * 4)
        for word in ('', 'legs'): c = Cont(); self.assertIsNone(self.start(c, env=dict(TRIM_LEG_FORCES=word))); self.assertIn('TRIM_LEG_FORCES must be off, stage1 or all', c.end[0])

    def test_braking_time_of_the_leg_law_is_that_of_the_track(self):
        c = Cont(); live = self.start(c); self.assertEqual(c.end, []); self.assertEqual(live.p['legs'].brake_s, TL.RL.STOP_RAMP_S)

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
        self.assertEqual((live.w_slot_s, live.c_slot_s, live.before_s), (1., {1: 1.5, 2: 1.}, dict(plan=7., check=7., law=7.))); self.assertEqual(self.entry.call_args.args[-1], dict(live.conn.flow.slots)); self.assertEqual((live.summary()['slots'], live.summary()['before_stage1_s']), (dict(live.conn.flow.slots), 7.)); self.assertEqual(live.waits, dict(picture_after_s=2.5, stop_picture_after_s=.8)); self.assertIn('2.500 s after the stop of the arm and at the earliest 0.800 s', ' '.join(c.lines))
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
        for kw, text in ((dict(entry=other), 'library entry'), (dict(calibration=None), 'no camera calibration'), (dict(slot='S14'), 'built for the part of S13 or S15 (got S14)'), (dict(slot='S16'), 'built for the part of S13 or S15 (got S16)'), (dict(slot='S07'), 'got S07'), (dict(slot='S25'), 'got S25'), (dict(slot='D01'), 'got D01'), (dict(slot=None), 'got None'), (dict(sp=refuse), 'planner not released'),
                         (dict(cand=dict(self.CAND, close={k: 0. for k in self.CAND['close']})), 'not clear'), (dict(cand=dict(self.CAND, contacts=[dict(digit='thumb'), dict(digit='index')])), 'must not have: contacts'), (dict(fit=mock.Mock(side_effect=OSError('planted'))), 'OSError: planted'),
                         (dict(env=dict(TRIM_RUN_B_STAGE1_SHA256='0' * 64)), 'stage 1 file refused'), (dict(env=dict(TRIM_RUN_B_STAGE1_SHA256='')), 'stage 1 file refused'),
                         (dict(env=dict(TRIM_RUN_B_STAGE1='')), 'FileNotFoundError'), (dict(env=dict(TRIM_WRIST_FIT='0')), 'needs TRIM_WRIST_FIT=1'),
                         (dict(env=dict(TRIM_TRANSFER_TICKS='90000')), 'ends the simulation inside run B'), (dict(env=dict(TRIM_RUN_B_CPUS='9999')), 'process not pinned'), (dict(env=dict(NUMPY_MADVISE_HUGEPAGE='1')), 'needs NUMPY_MADVISE_HUGEPAGE=0'), (dict(env=dict(TRIM_RUN_B_CPUS='')), 'TRIM_RUN_B_CPUS must name'), (dict(env=dict(TRIM_RUN_B_PICTURE_AFTER_S='')), 'needs TRIM_RUN_B_PICTURE_AFTER_S'), (dict(env=dict(TRIM_RUN_B_STOP_PICTURE_AFTER_S='')), 'needs TRIM_RUN_B_STOP_PICTURE_AFTER_S'), (dict(env=dict(TRIM_INSERT_STATE='truth')), 'needs TRIM_INSERT_STATE=own')):
            c = Cont()
            self.assertIsNone(self.start(c, **kw), text)
            self.assertEqual(len(c.end), 1); self.assertTrue(c.end[0].startswith('FAILED: run B refused at start: ')); self.assertIn(text, c.end[0])
            self.assertTrue('run_b' not in c.insert and c.tick_hook is None, 'half a flow is left')

    def test_the_part_of_S13(self):
        """The same parts are built for both slots, only the name of the held part differs. It comes from the slot of the order."""
        from . import arm_fk, vision
        got = {}
        for slot in RL.SOURCES:
            c, model = Cont(), mock.Mock(return_value='fit'); live = self.start(c, slot=slot, fit=model); self.assertEqual(c.end, []); planner = self.planner.call_args
            got[slot] = (live.held, model.call_args.args[1], planner.args[1:], [x.replace('part_' + slot, 'HELD').replace('slot ' + slot, 'SLOT') for x in c.lines if 'held part' not in x], [n for n in range(planner.args[0].nbody) if planner.args[0].body(n).name.startswith('part_')])
            self.assertIn('run B: held part part_%s (source slot %s of the order); body of the part in the model of the planner: part_S15' % (slot, slot), c.lines); self.assertEqual(live.summary()['held_part'], 'part_' + slot)
        self.assertEqual([x[0] for x in got.values()], ['part_S13', 'part_S15']); self.assertEqual(got['S13'][1:], got['S15'][1:]); self.assertEqual(len(got['S13'][4]), 1)       # same mesh, same grip links, one part in the model
        slots, parts = vision._design(str(Path(os.environ['TRIM_ROOT']).resolve()))
        with mock.patch.object(vision, '_design', return_value=(dict(slots, S13=dict(slots['S13'], part='part2')), parts)):                         # planted: another part lies in S13
            c = Cont(); self.assertIsNone(self.start(c, slot='S13')); self.assertIn('slot S13 holds part2, the model of the planner part1', c.end[0]); c = Cont(); self.assertIsNotNone(self.start(c)); self.assertEqual(c.end, [])
        for slot, text in (('S13', 'held part: part_S13; planner model: PathRefusal: own_links ('), ('S15', 'PathRefusal: own_links (')):                 # a refusal at the start that names the body of the planner
            c = Cont(); self.assertIsNone(self.start(c, slot=slot, entry=mock.Mock(side_effect=RPL.RBF.PathRefusal('own_links', (arm_fk.PART_BODY, 'torso_link'))))); self.assertTrue(c.end[0].startswith('FAILED: run B refused at start: ' + text), c.end[0])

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
        have = file_uses(os.path.dirname(os.path.abspath(RA.__file__))); imports = have.pop('imports'); self.assertEqual(have, LIVE_USES); self.assertEqual(imports, LIVE_IMPORTS)

    def test_a_new_import_is_found(self):
        """Any module from outside the package that a live module did not import before, also inside a function; another name for a module of PAIRS counts as another module."""
        here = os.path.dirname(os.path.abspath(RA.__file__))
        for name, new in (('run_b_flow', 'import linecache'), ('run_b_flow', 'def peek():\n    import runpy'), ('run_b_rack', 'from io import BytesIO'), ('run_b_rest', 'import pandas as pd'), ('sensor_contract', 'import shutil as s'), ('waist_law', 'import json')):
            with self.subTest(new), tempfile.TemporaryDirectory() as folder:
                for p in Path(here).glob('*.py'):
                    if p.stem != name: os.symlink(p, os.path.join(folder, p.name))
                Path(folder, name + '.py').write_text(Path(here, name + '.py').read_text() + '\n' + new + '\n'); have = file_uses(folder)['imports']; self.assertEqual([k for k in have if have[k] != LIVE_IMPORTS.get(k)], [name])

    def test_every_reading_place_of_the_driver_by_name(self):
        """See DRIVER_PLACES. The unchanged driver fits the list; plants, in memory only: a fourth place, one of the known places with another file, a path from a variable."""
        text = Path(RL.__file__).read_text(); self.assertEqual(places_of(text), DRIVER_PLACES); self.assertEqual(len(DRIVER_PLACES), LIVE_USES['places']['run_b_live'])
        task, listed, mem = "open('/proc/self/task/%s/schedstat' % n)", "os.listdir('/proc/self/task')", "open('/proc/meminfo')"
        for old, new in ((None, "\ndef peek():\n    return open('/proc/self/stat').read()\n"), (None, "\ndef peek(f):\n    return np.load(f)\n"), (None, "\ndef cpu_waited_2():\n    return os.listdir('/proc/self/task')\n"), (None, "\nfrom numpy import load\n"), (None, "\ndef peek(f):\n    return getattr(np, 'load')(f)\n"), (None, "\ndef peek(f, n):\n    return getattr(np, n)(f)\n"), (None, "\nfrom shutil import copy\n"), ("getattr(carry, k, None)", "getattr(carry, k + 'x', None)"),
                         (task, "open('/proc/self/task/%s/stat' % n)"), (task, "open('run_b_truth.json')"), (task, "open('/proc/self/task/%s/../../../var/x' % n)"), (task, "open('%s' % n)"), (task, "open('/proc/%s/schedstat' % n)"), (task, "open('/proc/self/task/%s/schedstat' % other)"),
                         (task, 'open(n)'), (task, "open('/proc/self/task/' + n)"), (task, "open(f'/proc/self/task/{n}/schedstat')"), (listed, 'os.listdir(where)'), (listed, "os.listdir('.')"), (mem, "open(os.environ['X'])")):
            with self.subTest(new.strip()):
                if old is not None: self.assertEqual(text.count(old), 1, old)
                planted = text + new if old is None else text.replace(old, new); compile(planted, 'run_b_live.py', 'exec')
                self.assertNotEqual(places_of(planted), DRIVER_PLACES)

    def test_no_decision_reads_the_times_of_the_processor(self):
        """cpu_all_s and cpu_wait_s are written into the records of the calculations and nothing else: no module but the driver knows the names, no code asks for them by key, and only the two places that measure call the functions."""
        names, keys, uses = {'cpu_waited', 'work_times'}, {'cpu_all_s', 'cpu_wait_s'}, []
        for p in sorted(Path(RL.__file__).resolve().parent.glob('*.py')):
            if p.name.startswith('test_'): continue
            def visit(node, where):
                for x in ast.iter_child_nodes(node):
                    if isinstance(x, ast.Constant) and isinstance(x.value, str) and x.value in keys or isinstance(x, ast.Attribute) and x.attr in names | keys: uses.append((p.name, where, 'READ'))
                    if isinstance(x, ast.Name) and x.id in names | keys: uses.append((p.name, where, x.id))
                    if isinstance(x, ast.keyword) and x.arg in keys: uses.append((p.name, where, x.arg))
                    visit(x, x.name if isinstance(x, (ast.FunctionDef, ast.ClassDef)) else where)
            visit(ast.parse(p.read_text()), '')
        self.assertEqual(sorted(uses), sorted([('run_b_live.py', 'work_times', 'cpu_waited'), ('run_b_live.py', 'work_times', 'cpu_all_s'), ('run_b_live.py', 'work_times', 'cpu_wait_s'), ('run_b_live.py', '__init__', 'cpu_all_s'), ('run_b_live.py', '__init__', 'cpu_wait_s'),
                                               ('run_b_live.py', '__init__', 'cpu_waited'), ('run_b_live.py', '_run', 'work_times'), ('run_b_live.py', '_rack_check', 'cpu_waited'), ('run_b_live.py', '_rack_check', 'work_times')]))

    def test_planted_reading_of_true_states_is_found(self):
        here = os.path.dirname(os.path.abspath(RA.__file__)); view = '                        from .replay import view\n'; save = "np.savez_compressed(folder/'trajectory.npz'"
        plants = [('engine.py', view, view.replace('view', 'view, render')), ('engine.py', view, '                        from . import replay\n'), ('run_b_flow.py', None, '\nfrom .replay import view\n'),
                  ('engine.py', save, "old=np.load(folder/'trajectory.npz') if 0 else None;" + save)]
        plants += [('run_b_rest.py', None, '\n%s\n' % x) for x in (
            "def peek(f): return np.load(f + '/trajectory.npz')", "def peek(f): return np.load(f + '/%s.npz' % 'trajectory')", "def peek(f): return open(f + '/trajectory.npz ' [:-1], 'rb')", "def peek(d): return [np.load(f) for f in d.glob('*.npz')]",
            "def peek(d): return next(d.glob('traj*'))", "rd = np.load", "from numpy import load as L", "def peek(d): return list(map(np.load, d))", "import zipfile\ndef peek(f): return zipfile.ZipFile(f)", "def peek(): return open('w')", "def peek(p): return p.open('r')",
            "import subprocess\ndef peek(f): return subprocess.run(['cat', f])", "import shutil\ndef peek(f): return shutil.copyfile(f, 'x')", "import cv2\ndef peek(f): return cv2.imread(f)", "from multiprocessing.shared_memory import SharedMemory", "def peek(): return np.load(os.environ['TRIM_HOLD_TRAJ'])", "def peek(f): return np.load(f + '/tick_truth.npz')", "def peek(f): return np.load(f + '/evaluation.npz')", "def peek(f): return np.load(f + '/' + 'traj' + 'ectory.npz')",
            "import importlib\ndef peek(f): return importlib.import_module('trimstack.replay').render(f)", "import trimstack\ndef peek(f): return trimstack.replay.render(f)", "def peek(f): return open(f, 'r+b')",
            "def peek(f): return getattr(np, 'load')(f)", "def peek(f, n): return getattr(np, n)(f)", "def peek(o, n): return list(map(getattr, o, n))", "import io\ndef peek(f): return io.FileIO(f)", "import io\ndef peek(f): return io.open_code(f)", "import linecache\ndef peek(f): return linecache.getlines(f)",
            "import fileinput\ndef peek(f): return list(fileinput.input(f))", "def peek(f): return os.popen('cat ' + f)", "import subprocess\ndef peek(f): return subprocess.getoutput('cat ' + f)", "import runpy\ndef peek(f): return runpy.run_path(f)", "import shutil\ndef peek(f): return shutil.copy(f, 'x')",
            "def peek(f): return np.fromregex(f, '.*', [('a', 'S1')])", "import pandas\ndef peek(f): return pandas.read_csv(f)", "import mmap\ndef peek(f): return mmap.mmap(f, 0)", "from fileinput import input as lines")]
        for name, old, new in plants:
            with self.subTest(plant=new.strip()), tempfile.TemporaryDirectory() as folder:
                for p in Path(here).glob('*.py'):
                    if p.name != name: os.symlink(p, os.path.join(folder, p.name))
                text = Path(here, name).read_text()
                if old is not None: self.assertEqual(text.count(old), 1)
                new = text + new if old is None else text.replace(old, new); compile(new, name, 'exec'); Path(folder, name).write_text(new)
                have = file_uses(folder); del have['imports']; self.assertNotEqual(have, LIVE_USES)      # without the help of the list of imports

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
        for more, why in self.LOWEST_A: (self.assertIn(why, text(dict(env, **more))) if why else self.assertNotIn('run B switch', text(dict(env, **more))))
        self.assertIn('planner not released', text(env, mock.Mock(side_effect=RPL.RBF.PathRefusal('planner not released', 'x'))))
        self.assertIn('library entry', text(env, entry=mock.Mock(side_effect=RPL.RBF.PathRefusal('library entry', 'x'))))
        self.assertIn('TRIM_TRANSFER_TICKS (140999) ends the simulation inside run B; at least 141000', text(dict(env, TRIM_TRANSFER_TICKS='140999')))
        self.assertIn('TRIM_TRANSFER_TICKS (90000)', text({k: v for k, v in env.items() if k != 'TRIM_TRANSFER_TICKS'}))
        self.assertIn(('PASS', 'older part pose estimate not computed (carry.py)'), launch_check.check(env)); self.assertNotIn('older part pose', str(launch_check.check(dict(env, TRIM_RUN_B='rest'))))
        from . import carry as CA
        for bad in (dict(side_effect=TypeError('planted')), dict(return_value=dict(ok=True, T_wrist_part=np.eye(4), reason='accepted')), dict(return_value=dict(ok=False, T_wrist_part=None, reason='ambiguous'))):
            with mock.patch.object(CA.Carry, '_dock_in_hand_call', **bad):
                self.assertIn('the older part pose estimate of the carry would be computed', text(env))



class ProgramFiles(unittest.TestCase):
    """Which program files the policy process had loaded (run_record.policy_with_program_files): for the evaluation, no part of any decision. The real process is started by the start check of the launch folder."""
    def go(self, folder, policy):
        from multiprocessing import Pipe
        from . import policy as P
        self.a, b = Pipe()
        with mock.patch.object(P, 'run_policy', policy): run_record.policy_with_program_files(os.path.join(folder, 'program_files'), b, 'x', 5)

    def test_before_the_first_tick_and_after_the_last(self):
        with tempfile.TemporaryDirectory() as folder:
            seen, there = [], lambda: sorted(x[len('program_files_'):-len('.json')] for x in os.listdir(folder))
            def policy(pipe, *args):
                seen.append((args, there())); pipe.send('ready'); self.assertNotIn('send', vars(pipe)); self.assertTrue(self.a.poll(1)); self.assertEqual(self.a.recv(), 'ready')
                seen.append(there()); pipe.send([1, 2]); self.assertEqual(self.a.recv(), [1, 2]); seen.append(there()); pipe.close()
            self.go(folder, policy); self.assertEqual(seen, [(('x', 5), []), ['before'], ['before']]); self.assertEqual(there(), ['after', 'before'])
            here = Path(run_record.__file__).resolve().parent; have = [json.loads(Path(folder, 'program_files_%s.json' % n).read_text()) for n in ('before', 'after')]; self.assertEqual(*have); own = Path(run_record.__file__).parent.name
            self.assertEqual({k: list(x) for k, x in have[0].items() if k != 'files'}, dict(libraries=['numpy', 'mujoco', 'scipy', 'OpenGL'])); self.assertEqual(have[0]['libraries']['numpy'], '%s %s' % (np.__version__, os.path.dirname(np.__file__)))
            for n in 'policy carry insert_cont insert_arm run_b_assembly run_b_live run_b_flow run_b_parts run_b_planner run_b_connection run_b_rest run_b_rack run_b_wrist rest_feet rest_pose standhold armhold_law arm_fk carry_plan foot_flat waist_law run_record'.split():      # what a run with run B always loads; its wrist estimate comes later (second list)
                self.assertEqual(have[0]['files']['%s/%s.py' % (own, n)], hashlib.sha256((here / (n + '.py')).read_bytes()).hexdigest(), n)

    def test_every_loaded_file_below_the_folder_and_no_other(self):
        package = run_record.__name__.split('.')[0]; lib, own = types.ModuleType('planted_4'), types.ModuleType('own'); lib.__file__, own.__file__ = '/x/site-packages/a.py', '/x/site-packages/b.py'      # an installed library is left out, but not one with our name
        m, out = types.ModuleType('planted'), types.ModuleType('planted_2'); m.__file__, out.__file__ = str(Path(run_record.__file__).parent / 'recipe.py'), '/x/elsewhere/x.py'; before = run_record.program_files(); name = Path(run_record.__file__).parent.name + '/recipe.py'
        with mock.patch.dict(sys.modules, planted=m, planted_2=out, planted_3=types.ModuleType('planted_3'), planted_4=lib, **{package + '.planted': own}): now = run_record.program_files()
        self.assertEqual(set(now) - set(before), {name, out.__file__, own.__file__} - set(before)); self.assertIn(name, now); self.assertEqual(now[out.__file__], 'missing')      # a file from elsewhere stands there with its whole path
        home = str(Path(sys.modules[package].__file__).parents[1]) + '/'; self.assertFalse([k for k in before if 'numpy' in k or k.startswith('/') and not k.startswith(home)])                                             # none in the good case (the package file: tests with a changed file in front)

    def test_library_versions(self):
        m = types.ModuleType('scipy'); m.__version__, m.__file__ = '9.9', '/x/lib/scipy/__init__.py'
        with mock.patch.dict(sys.modules, scipy=m, numpy=types.ModuleType('numpy')):
            with mock.patch.dict(sys.modules): sys.modules.pop('OpenGL', None); x = run_record.libraries()
        self.assertEqual((x['scipy'], x['OpenGL']), ('9.9 /x/lib/scipy', 'not loaded')); self.assertTrue(x['numpy'].startswith('no version ')); self.assertIn(' /', x['mujoco'])

    def test_an_import_that_fails_reaches_the_engine_by_name(self):
        """With the real run_policy (only the mission is a stand-in): the engine gets the error instead of "ready", and it starts no run then. An error of the mission itself arrives with its own text, even if the import would fail too."""
        import trimstack
        from multiprocessing import Pipe
        from . import policy as P, run_b_rack
        full, was = run_b_rack.__name__, trimstack.run_b_rack; bad = mock.patch.dict(sys.modules, {full: None})
        for planted, mission, want in ((True, mock.Mock(), 'run_b_rack'), (True, mock.Mock(side_effect=ValueError('mission planted')), 'mission planted'), (False, mock.Mock(), None)):
            with self.subTest(want), tempfile.TemporaryDirectory() as folder, mock.patch.object(P, 'Mission', mission), bad if planted else contextlib.nullcontext():
                a, b = Pipe(); a.send(None)
                if planted: del trimstack.run_b_rack
                try:
                    with self.assertRaisesRegex(Exception, want) if want else contextlib.nullcontext(): run_record.policy_with_program_files(os.path.join(folder, 'program_files'), b, *[None] * 3)
                finally: trimstack.run_b_rack = was
                got = a.recv(); there = sorted(os.listdir(folder))
                if want: self.assertEqual(list(got), ['error']); self.assertIn(want, got['error']); self.assertEqual(there, ['program_files_after.json'])
                else: self.assertEqual(got, 'ready'); self.assertEqual(there, ['program_files_after.json', 'program_files_before.json'])
                self.assertRaises((EOFError, ConnectionResetError), a.recv)      # nothing after it

    def test_an_error_neither_hides_the_end_nor_stops_the_policy(self):
        def bad(pipe, *args): pipe.send('ready'); raise ValueError('planted')
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(ValueError, 'planted'): self.go(folder, bad)
            self.assertEqual(len(os.listdir(folder)), 2); text = io.StringIO(); got = []
            with contextlib.redirect_stdout(text): self.go(os.path.join(folder, 'not', 'there'), lambda pipe, *args: (pipe.send('ready'), got.append(self.a.recv())))
            self.assertEqual(got, ['ready']); self.assertEqual(text.getvalue().count('program files not recorded'), 2); self.assertEqual(len(os.listdir(folder)), 2)

    def test_the_engine_starts_it_for_run_b_only(self):
        """Same arguments with and without it; without TRIM_RUN_B=1 the call is the one of before."""
        tree = ast.parse(Path(RA.__file__).with_name('engine.py').read_text()); calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and ast.unparse(n.func) == 'ctx.Process']
        self.assertEqual([ast.unparse(c) for c in calls], ["ctx.Process(target=policy_with_program_files, args=(str(folder / 'program_files'),) + policy_args)", 'ctx.Process(target=run_policy, args=policy_args)'])
        branch = [n for n in ast.walk(tree) if isinstance(n, ast.If) and calls[0] in ast.walk(n) and calls[1] in ast.walk(n)][-1]; self.assertEqual(ast.unparse(branch.test), "os.environ.get('TRIM_RUN_B') == '1'"); self.assertTrue(any(calls[0] in ast.walk(x) for x in branch.body) and any(calls[1] in ast.walk(x) for x in branch.orelse))
        given = [n for n in ast.walk(tree) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == 'policy_args']; self.assertEqual(len(given), 1); self.assertTrue(ast.unparse(given[0].value).startswith('(b, inputs, public_order, public_library, weights, settings, '))


if __name__ == '__main__':
    unittest.main()
