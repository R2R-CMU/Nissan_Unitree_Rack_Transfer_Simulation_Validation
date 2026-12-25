"""Offline replay of run B: timing table, arguments, and that no live module uses it. The replay itself needs a recorded run and is not run here."""
import ast
import shutil
import subprocess
import sys
import tempfile
import contextlib
import io
import json
import mmap
import os
import re
import time
import types
import unittest
from pathlib import Path
from unittest import mock

import mujoco as mj
import numpy as np

from . import policy, wrist_fit
from . import run_b_flow, run_b_live, run_b_rack
from . import run_b_replay as RR
from .test_shared_design import shared_design


class Replay(unittest.TestCase):
    def quiet(self, *a):
        with contextlib.redirect_stdout(io.StringIO()):
            return RR.measure(*a, np.random.default_rng(1))

    def test_timing_table(self):
        with tempfile.TemporaryDirectory() as folder:
            W0 = np.eye(4)

            def correct(leg, t, W):
                np.save(os.path.join(folder, '%d.npy' % os.getpid()), W)
                if len(os.listdir(folder)) == 2: raise ValueError('planted')
            c = self.quiet('correction, leg 1', 1., correct, (1, 40., W0), {}, 5)
            seen = [np.load(os.path.join(folder, f)) for f in os.listdir(folder)]                 # one file per process
        self.assertEqual((c['calls'], c['refused'], c['reasons'], c['fits'], len(c['wall_s'])), (5, 1, ['ValueError: planted'], False, 4))      # refused calls: not in the times, and the case does not fit
        self.assertEqual((len(seen), len({W.tobytes() for W in seen})), (5, 5)); self.assertTrue(0. < max(np.abs(W[:3, 3]).max() for W in seen) <= 1e-3); self.assertTrue(np.array_equal(W0, np.eye(4)))      # another part pose each time, the case stays as it was
        for W in seen: self.assertLessEqual(np.degrees(np.arccos(np.clip((np.trace(W[:3, :3]) - 1.) / 2., -1., 1.))), .3 * 3 ** .5 + 1e-9)
        s = self.quiet('slow one', .02, lambda: time.sleep(.02), (), {}, 5)
        self.assertEqual((len(s['user_s']), len(s['system_s']), len(c['user_s']), len(c['system_s'])), (5, 5, 4, 4))
        self.assertGreaterEqual(s['median_s'], .02); self.assertAlmostEqual(s['p95_x_1_3_s'], 1.3 * float(np.percentile(s['wall_s'], 95))); self.assertFalse(s['fits'])
        own = lambda slot, t, why='': self.quiet('own clock', slot, lambda: (t, why), (), None, 5)
        self.assertEqual([own(1., .5)[k] for k in ('median_s', 'refused', 'fits')], [.5, 0, True]); self.assertFalse(own(.6, .5)['fits']); self.assertIsNone(own(None, .5)['fits'])      # .5 s x 1.3 = .65 s
        t = iter([4.] * 29 + [7.5]); r = self.quiet('one slow call', 7., lambda: (next(t), ''), (), None, 30); self.assertEqual((r['fits'], r['slot_needed_s']), (False, 1.05 * 7.5)); self.assertLess(r['p95_x_1_3_s'], 7.)      # the largest value plus 5 % counts, too
        r = own(1., .9, 'planted'); self.assertEqual((r['refused'], r['reasons'], r['fits']), (5, ['planted'], False)); self.assertTrue(np.isnan(r['p95_s']))

    def test_correction_and_rack_check_are_measured_together(self):
        """Setting refuse: measure() gives the correction another part pose at every call. The rack check must get the same one: otherwise it refuses every call, and the slot has no measured time."""
        W0, picture = np.eye(4), dict(t=0., depth=None, joints=np.zeros(43)); W0[:3, 3] = .1, .05, 0.

        def correct(paths, shift, W, t, **k): return dict(path=dict(geo=None, W=np.array(W, float)), margins_mm={})

        def check(leg, picture, W, result):
            if not np.array_equal(W, result['path']['W']): raise ValueError('another part pose')
            return dict(rule=0, text='', reduced_mm={k: 55. for k in run_b_flow.MARGIN_KEYS})
        both = lambda f: run_b_live.RunBLive._correct_and_check(types.SimpleNamespace(p=dict(correct=correct, rack_check=f), rack_checks=[], W=W0.copy()), 1., 1, picture)
        r = self.quiet('correction, leg 1', 1.5, both(check), ({}, [0.] * 6, W0, 1.), {}, 3); self.assertEqual((r['calls'], r['refused'], r['reasons'], r['fits']), (3, 0, [], True))
        r = self.quiet('correction, leg 1', 1.5, both(run_b_rack.RackCheck(None, None, [0], rack=object())), ({}, [0.] * 6, W0, 1.), {}, 3)                    # the real check gets past its comparison and fails at the planner that this test does not have
        self.assertEqual(r['refused'], 3); self.assertNotIn('another part pose', ' '.join(r['reasons'])); self.assertIn("has no attribute 'rigid'", ' '.join(r['reasons']))

    def test_load_and_memory_before_and_after_each_call(self):
        with mock.patch.object(os, 'getloadavg', side_effect=[(float(k), 0., 0.) for k in (3, 4, 9, 5)]), mock.patch.object(run_b_live, 'free_gb', side_effect=[30., 28., 29., 31.]):
            r = self.quiet('own clock', 1., lambda: (.1, ''), (), None, 2)
        self.assertEqual((r['load_before_after'], r['load_max']), ([[3., 4.], [9., 5.]], 9.))
        self.assertEqual((r['free_gb_before_after'], r['free_gb_min'], r['user_s']), ([[30., 28.], [29., 31.]], 28., []))
        with open('/proc/meminfo') as f: total = int(f.readline().split()[1]) / 1048576.
        self.assertTrue(0. < run_b_live.free_gb() < total)

    def test_forked(self):
        """New process, state of the caller at that moment, nothing comes back into the caller; end without an answer, no answer in time and a refusal are named."""
        state = dict(calls=0)

        def first_call_is_slow(*x):
            state['calls'] += 1; time.sleep(.05 if state['calls'] == 1 else 0.)
        t = [RR.forked(first_call_is_slow, (), {})[0] for _ in range(3)]; self.assertGreaterEqual(min(t), .05); self.assertEqual(state, dict(calls=0))
        self.assertEqual(RR.forked(lambda a, b=0: 1 / b, (1,), dict(b=0))[1], 'ZeroDivisionError: division by zero')
        self.assertEqual(RR.forked(lambda: os._exit(3), (), {})[1], 'the process ended without an answer')
        t0 = time.perf_counter(); self.assertEqual(RR.forked(time.sleep, (30.,), {}, .2)[1], 'no answer after 0 s'); self.assertLess(time.perf_counter() - t0, 5.)
        def busy(s):
            end = time.process_time() + s
            while time.process_time() < end: sum(range(20000))      # asking the clock is work of the system, so not too often
        def memory(s):
            end = time.process_time() + s
            while time.process_time() < end:
                with mmap.mmap(-1, 1 << 22) as m: m[::4096] = b'x' * (1 << 10)      # new pages all the time: work of the system
        s, why, u, k = RR.forked(busy, (.2,), {}); self.assertTrue(.19 <= u + k <= s + .02 and u > .1, (s, u, k)); s, why, u, k = RR.forked(time.sleep, (.1,), {}); self.assertTrue(u + k < .05 < .1 <= s, (s, u, k))      # computing and waiting are told apart
        s, why, u, k = RR.forked(memory, (.2,), {}); self.assertTrue(.19 <= u + k <= s + .02 and k > .05, (s, u, k))                                    # and the work of the system in the name of the program
        with self.assertRaises(ChildProcessError): os.waitpid(-1, os.WNOHANG)                       # no process is left

    def test_measured_before_the_first_call(self):
        """Every name once, before the calculation of the replay itself, with its own function and arguments; the calculation and its times stay those of the live module."""
        from .run_b_live import SlotJob
        log, table = [], {}; fn = lambda x, y=0: log.append((x, y)) or x + y; other = lambda x: time.sleep(.03)
        job = RR.measured_jobs(SlotJob, lambda name: 3 if name == 'a' else 2, table, np.random.default_rng(1), lambda name: (other, (1,), {}) if name == 'from a record' else None)
        with contextlib.redirect_stdout(io.StringIO()):
            j = [job(n, 5., 1., fn, (2,), dict(y=3)) for n in ('a', 'a', 'from a record', 'rest pose (all head pictures so far)')]
        self.assertEqual((list(table), [r['calls'] for r in table.values()], [x.take() for x in j], log), (['a', 'from a record'], [3, 2], [5] * 4, [(2, 3)] * 4))
        self.assertGreaterEqual(table['from a record']['median_s'], .03); self.assertLess(j[2].rec['wall_s'], .03); self.assertEqual(table['a']['slot_s'], 1.)

    def test_new_process_each_time(self):
        self.assertEqual(len({os.getpid(), RR.in_new_process(os.getpid), RR.in_new_process(os.getpid)}), 3)

    def test_first_part_pose(self):
        """Only the call is timed, not the building of the parts; a refusal comes back with its reason."""
        W = np.eye(4)
        for ok, why in ((True, ''), (False, 'WristRefusal: W refused: planted')):
            def walk_end(depth, joints, age):
                time.sleep(.02); return dict(ok=ok, reason='planted', T_wrist_part=W if ok else None, used_mm=(1., 35.), used_deg=(.1, 6.))
            with mock.patch.object(wrist_fit, 'WristFit', side_effect=lambda *x: time.sleep(.2) or mock.Mock(walk_end=walk_end)) as made, mock.patch.object(policy, 'cad_path', return_value='cad'):
                s, reason, user, system = RR.first_part_pose('root', 'S15', 'cal', W, 'depth', 'joints', 30.5)
            self.assertEqual((reason, made.call_args.args), (why, ('root', 'cad', 'cal', W))); self.assertTrue(.02 <= s < .15, s); self.assertTrue(0. <= user + system < .15)

    def test_missing_argument_and_existing_file(self):
        base = ['run', '/dev/null', '--template', 'a', '--stage1', 'b', '--entry', 'c', '--later-W', 'd', '--odometry', '0', '0', '--picture-after', '1', '--stop-picture-after', '.5']
        more = ['--drift-a', '2', '--drift-b', '2', '--body-motion', '1,1,1;1,1,1', '--arm-lag', '.5,.1,.8', '--turn=-1,0,0;0,0,0;3,6;0', '--turn-source=truth:0', '--late-picture=off', '--slots-s=1.0,1.0,6.0']
        with contextlib.redirect_stderr(io.StringIO()) as err, mock.patch.object(RR, 'replay', side_effect=AssertionError('started')):
            for args, text in ((base[:-2] + more, '--stop-picture-after'), (base[:-4] + base[-2:] + more, '--picture-after'), (base[:8] + base[10:] + more, '--later-W'), (base + more[2:], '--drift-a'), (base + more[:2] + more[4:], '--drift-b'), (base + more[:4] + more[6:], '--body-motion'), (base + more[:6] + more[8:], '--arm-lag'), (base + more[:8] + more[9:], 'required: --turn'), (base + more[:9] + more[10:], 'required: --turn-source'), (base + more[:10] + more[11:], 'required: --late-picture'), (base + more[:11] + more[12:], 'required: --slots-s'), (base + more, 'exists')):
                with self.assertRaises(SystemExit):
                    RR.main(args)
                self.assertIn(text, err.getvalue().splitlines()[-1])

    def test_exit_code(self):
        base = ['run', '/nowhere/out.json', '--template', __file__, '--stage1', __file__, '--entry', __file__, '--later-W', 'd', '--odometry', '0', '0', '--picture-after', '1', '--stop-picture-after', '.5', '--drift-a', '2', '--drift-b', '2', '--body-motion', '1,1,1;1,1,1', '--arm-lag', '.5,.1,.8', '--turn=-1,0,0;0,0,0;3,6;0', '--turn-source=truth:0', '--late-picture=off', '--slots-s=1.0,1.0,6.0']
        for state, code in (('done', 0), ('refused', 1), (None, 1)):
            with mock.patch.object(RR, 'replay', return_value=state), mock.patch.dict(os.environ, {'TRIM_ROOT': 'x'}):
                self.assertEqual(RR.main(base), code)

    def test_balance_law_as_the_carry_builds_it(self):
        """Same call as in the carry: rows of the present pose, two equal ones, split preparation, no attitude integral."""
        from . import arm_fk, armhold_law as AH
        from .insert_cont import PATH_JOINTS
        arm = mock.Mock(); arm.m.joint = lambda n: mock.Mock(qposadr=[7 + PATH_JOINTS.index(n)]); j = np.arange(43.)
        with mock.patch.object(arm_fk, 'part_scene_json', return_value=('kg', 'com')), mock.patch.object(AH, 'build_hold_law', return_value='law') as b:
            self.assertEqual(RR.hold_law('root', arm)(j, 'i', 'p', 'W'), 'law')
        self.assertTrue(np.array_equal(b.call_args.args[1], np.tile(np.arange(float(len(PATH_JOINTS))), (2, 1)))); self.assertEqual(b.call_args.kwargs, dict(split_prep=True, ki_att=0.))
        carry = (Path(RR.__file__).resolve().parent / 'carry.py').read_text(); self.assertIn('h_build=((lambda joints, imu, pxyz, W: AH.build_hold_law(', carry)

    def test_limits_of_the_table_are_those_of_the_narrowest_calculation(self):
        """A calculation measured only up to load 8 or only down to 40 GB says nothing about load 9 or 35 GB, whatever the others were measured at."""
        src = Path(RR.__file__).read_text(); line = next(x.strip() for x in src.splitlines() if x.strip().startswith('top, low, cpus = ')); out = {}
        exec(line, dict(os=os, table=dict(a=dict(load_max=8., free_gb_min=30.), b=dict(load_max=12., free_gb_min=40.))), out)
        self.assertEqual((out['top'], out['low']), (8., 40.)); self.assertIn('load_limit=top, memory_limit_gb=low', src)


class Offline(unittest.TestCase):
    """The replay takes a recorded part pose, run_b_pictures reads the true one from the simulator. Neither may reach the live program: by name in a file, by a written import
    anywhere below a live entry point (also inside a function), or loaded when the live modules are imported. NOT seen: a name put together by calculation inside a function."""
    MODULES = ('run_b_replay', 'run_b_pictures', 'run_b_old_runs')
    MAY_NAME = ('run_b_replay.py', 'test_run_b_replay.py', 'test_wrist_fit.py', 'test_run_b_pictures.py')      # nobody else, no other test either
    NAMES = r'run_b_replay|run_b_pictures(?!\.npz)|later_W|W_stage2'      # run_b_pictures.npz is a file that the live run writes: its own wrist pictures, for the evaluation
    OLD_RUNS = 'run_b_old_runs', ('run_b_replay.py',)      # numbers of the runs up to f1, some from simulator truth: named by this file only, and by tests
    ENTRY = ('recipe_run', 'engine', 'policy', 'carry', 'insert_cont', 'launch_check', 'run_b_start_check', 'run_b_live', 'run_b_assembly', 'run_b_rest', 'run_b_wrist',
             'slot_release', 'slot_plan', 'slot_library')      # start program, start checks, simulation process, policy process and what it loads for run B; the planner files, which run_b_planner runs from their checked bytes

    def named(self, folder):
        return sorted(p.name for p in folder.glob('*.py') if p.name not in self.MAY_NAME and re.search(self.NAMES, p.read_text()) or not p.name.startswith('test_') and p.name not in self.OLD_RUNS[1] and self.OLD_RUNS[0] in p.read_text())

    @staticmethod
    def imports(path):
        out = set()
        for n in ast.walk(ast.parse(path.read_text())):
            if isinstance(n, ast.Import):
                out |= {a.name.split('.')[1] for a in n.names if a.name.startswith('trimstack.')}
            elif isinstance(n, ast.ImportFrom) and (n.level or (n.module or '').split('.')[0] == 'trimstack'):
                m = (n.module or '').removeprefix('trimstack').lstrip('.')
                out |= {m.split('.')[0]} if m else {a.name for a in n.names}
        return out

    def reached(self, folder):
        """(offline modules and tests that an entry point reaches through imports, with the module that imports them; all modules reached)"""
        have, seen, todo, bad = {p.stem for p in folder.glob('*.py')}, set(), list(self.ENTRY), []
        while todo:
            m = todo.pop()
            if m in seen:
                continue
            seen.add(m)
            for u in sorted(self.imports(folder / (m + '.py')) & have):
                bad += [(m, u)] if u in self.MODULES or u.startswith('test_') else []
                todo.append(u)
        self.assertGreater(len(seen), 40)                      # the way through the program was really followed
        return bad, sorted(seen)

    def loaded(self, folder):
        """Offline modules and tests that are loaded after importing every module that the live program reaches, in a new process."""
        live = [m for m in self.reached(folder)[1] if m not in self.MODULES and not m.startswith('test_')]
        code = "import importlib, sys\nsys.path[:0] = sys.argv[1:3]\nfor n in sys.argv[3:]: importlib.import_module('trimstack.' + n)\nimport trimstack\nprint('LOADED', trimstack.__file__, *sorted(k.split('.')[1] for k in sys.modules if k.startswith('trimstack.')))"
        r = subprocess.run([sys.executable, '-B', '-W', 'ignore', '-c', code, str(folder.parent), str(Path(RR.__file__).resolve().parents[1]), *live], capture_output=True, text=True, env={k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}, cwd=str(folder.parent))
        line = [x for x in r.stdout.splitlines() if x.startswith('LOADED')]; self.assertTrue(line, r.stderr[-1500:]); where, names = line[0].split()[1], line[0].split()[2:]; self.assertEqual(Path(where).parent, folder)      # the copy, not the tree
        self.assertTrue(set(live) <= set(names)); return [n for n in names if n in self.MODULES or n.startswith('test_')]

    def test_no_live_module_uses_the_replay_or_the_true_pictures(self):
        here = Path(RR.__file__).resolve().parent
        self.assertEqual(self.named(here), []); self.assertEqual(self.reached(here)[0], []); self.assertEqual(self.loaded(here), [])

    def test_planted_uses_are_found(self):
        here = Path(RR.__file__).resolve().parent
        with tempfile.TemporaryDirectory() as d:
            t = Path(d) / 'trimstack'; t.mkdir(); [shutil.copy(p, t) for p in here.glob('*.py')]
            (t / 'run_b_pictures.py').write_text('TRUE = 1\n'); wrist = (t / 'run_b_wrist.py').read_text()
            for text in ('\nfrom .run_b_old_runs import OLD_KINDS\n', '\ndef late():\n    from . import run_b_old_runs\n    return run_b_old_runs.UP_TO_F1\n'):
                (t / 'run_b_wrist.py').write_text(wrist + text); self.assertEqual(self.named(t), ['run_b_wrist.py']); self.assertEqual(self.reached(t)[0], [('run_b_wrist', 'run_b_old_runs')])
            (t / 'run_b_wrist.py').write_text(wrist + '\n# numbers: run_b_old_runs\n'); self.assertEqual(self.named(t), ['run_b_wrist.py'])                 # the name alone, in a comment
            for text in ('\nfrom . import run_b_pictures\n', '\ndef late():\n    from .run_b_pictures import TRUE\n    return TRUE\n'):      # a live module, at its start or only inside a function
                (t / 'run_b_wrist.py').write_text(wrist + text); self.assertEqual(self.named(t), ['run_b_wrist.py']); self.assertEqual(self.reached(t)[0], [('run_b_wrist', 'run_b_pictures')])
            (t / 'run_b_wrist.py').write_text(wrist); hidden = "\nimport importlib\nimportlib.import_module('trimstack.run_b_' + 'pictures')\n"
            for f in ('run_b_wrist.py', 'wrist_fit.py'):                       # the name is put together when the file is loaded; wrist_fit is imported only inside a function
                old = (t / f).read_text(); (t / f).write_text(old + hidden); self.assertEqual((self.named(t), self.reached(t)[0]), ([], [])); self.assertEqual(self.loaded(t), ['run_b_pictures']); (t / f).write_text(old)
            old = (t / 'slot_plan.py').read_text(); (t / 'slot_plan.py').write_text(old + '\nfrom . import test_wrist_fit\n'); self.assertEqual(self.reached(t)[0], [('slot_plan', 'test_wrist_fit')]); (t / 'slot_plan.py').write_text(old)
            (t / 'test_another.py').write_text('from . import run_b_replay\n')                           # a second test file with another name
            self.assertEqual(self.named(t), ['test_another.py'])


class HandOver(unittest.TestCase):
    """The joints that the replay feeds after the hand-over: the applied arm torque goes on without a jump. fed() is the only place where the replay makes them."""

    def largest(self, feed):
        kp, kd, ff = np.array([120.] * 7 + [600.]), np.array([2.5] * 7 + [25.]), np.linspace(-.2, .3, 8)
        law, row0, gap = run_b_live.ArmLaw(kp, kd, np.full(8, 1e3), lambda *s: ff), np.linspace(.1, .8, 8), np.linspace(-.7e-3, .7e-3, 8)
        applied, joints = ff + np.array([.01] * 7 + [.2]), np.zeros(10); joints[2:] = row0 + gap
        live = mock.Mock(track=None, arm=law, p=dict(arm_q=np.arange(2, 10), arm_v=np.arange(2, 10)))
        self.assertTrue(np.array_equal(feed(joints, np.ones(10), live, 0.)[0], joints)); self.assertTrue(np.array_equal(feed(joints, np.ones(10), live, 0.)[1], np.ones(10)))      # before: the record
        self.assertEqual(law.start(5., row0, joints[2:], np.zeros(8), (None,), applied), ''); live.track = mock.Mock(q=row0, v=np.zeros(8)); out = []
        for k in range(1601):
            j, r = feed(joints, np.ones(10), live, 5. + k / 1000.); self.assertTrue(np.array_equal(j[:2], joints[:2]) and not r[:2].any())
            out.append(np.abs(law.torque(5. + k / 1000., row0, np.zeros(8), j[2:], r[2:], (None,)) - applied - kd * -r[2:]).max())      # without the damping of the shrinking gap
        self.assertLess(np.abs(j[2:] - row0).max(), 1e-12)                                         # the gap has gone after the blend
        return max(out)

    def test_torque_goes_on_without_a_jump(self):
        self.assertLess(self.largest(RR.fed), 1e-9)

        def old(joints, rates, live, t):
            j, r = np.array(joints), np.array(rates)
            if live.track is not None: j[live.p['arm_q']] = live.track.q; r[:] = 0.
            return j, r
        self.assertGreater(self.largest(old), .4)                                                  # what the replay did before: 600 Nm/rad x 0.7 mrad on the waist

    def moving(self, feed):
        """The real target runs up to a speed as in stage 1 (elbow 0.0375 rad/s) while the start gap shrinks; in each tick first the feed, then the target, then the torque. Returns the largest torque
        beside feedforward and held offset, as the contact guard sees it, without what one tick of delay leaves (gain x speed x 1 ms); and the largest error of the fed speed against the fed joints."""
        kp, kd, ff = np.array([255.] * 4 + [120.] * 3 + [600.]), np.array([9.] * 4 + [2.5] * 3 + [25.]), np.linspace(-.2, .3, 8); row0, gap = np.linspace(.1, .8, 8), np.linspace(-.7e-3, .7e-3, 8)
        speed = np.array([.03, -.02, .01, .0375, -.02, .03, .01, .015]); s = np.arange(0., 2.51, .01); rows = row0 + np.outer(np.where(s < .5, s * s, s - .25), speed)
        law, live = run_b_live.ArmLaw(kp, kd, np.full(8, 1e3), lambda *x: ff), mock.Mock(p=dict(arm_q=np.arange(2, 10), arm_v=np.arange(2, 10))); live.track, live.arm = run_b_live.Track(row0), law
        applied, joints = ff + np.array([.01] * 7 + [.2]), np.zeros(10); joints[2:] = row0 + gap; self.assertEqual(law.start(5., row0, joints[2:], np.zeros(8), (None,), applied), ''); live.track.play(5., s, rows, 'stage1')
        force, err, last = 0., 0., None
        for k in range(2500):
            t = 5. + k / 1000.; j, r = feed(joints, np.ones(10), live, t); q, v = live.track.update(t)
            force = max(force, np.abs(law.torque(t, q, v, j[2:], r[2:], (None,)) - applied - kp * v * 1e-3).max())
            if last is not None: err = max(err, np.abs((j[2:] - last) / 1e-3 - r[2:]).max())
            last = j[2:]
        return force, err

    def test_moving_arm_gives_no_force(self):
        force, err = self.moving(RR.fed); self.assertLess(force, .03); self.assertLess(err, 3e-4, err)

        def still(joints, rates, live, t):
            j, r = RR.fed(joints, rates, live, t); r[:] = 0.; return j, r
        self.assertGreater(self.moving(still)[0], .3)                                              # what the replay did before: 9 Nm s/rad x 0.0375 rad/s on the elbow

    def test_only_place(self):
        text = Path(RR.__file__).read_text(); self.assertEqual(text.count('live.track.q'), 3)      # twice in fed(), once in the record of the rows
        self.assertEqual(text.count("fed(D['joints'][i], D['rates'][i], live, t)"), 1); self.assertNotIn('j[aq]', text)



RECORD, SETTINGS = os.environ.get('TRIM_RUN_B_RECORD'), os.environ.get('TRIM_RUN_B_RECORD_ENV')


@unittest.skipUnless(RECORD and SETTINGS, 'needs TRIM_RUN_B_RECORD (run B r2 of seed 25, read only) and TRIM_RUN_B_RECORD_ENV (settings of its start)')
class Record(unittest.TestCase):
    """The program on the record of run r2 (body, waist, sensors, torques and wrist pictures as they were, real planner, real fits). Distances of the part to the shelf at the 0.20 m stop, 52.766 and
    54.769 s: 13.03 and 11.13 mm true (state of the simulator, calculated twice independently), 18.37 and 16.15 mm in the program of r2. About 4 minutes per replay."""
    TRUE, OF_R2, NEAR_MM = (13.03, 11.13), (18.37, 16.15), .3

    @classmethod
    def setUpClass(cls): cls.folder, cls.design = tempfile.mkdtemp(prefix='run_b_record_', dir=os.environ.get('TMPDIR')), shared_design(RECORD)      # results of all replays, about 4 MB each, stay

    def replay(self, *more):
        rc, o, out, text = RR.as_started(RECORD, SETTINGS, self.folder, self.design, '--recorded', *more)
        self.assertIsNotNone(o, text[-2500:]); self.assertEqual(o['summary']['errors'], []); return o['reason'], o['summary'], np.load(out.replace('.json', '.npz'))['rows']

    def shelf(self, s, why):
        """Distances to the shelf that the two refusals of leg 2 name."""
        d = [float(x) for x in re.findall(r'drift rule \(leg 2\): part_z- free distance [\d.]+ mm \(distance ([\d.]+) - 3.0\)', ' '.join(str(e) for e in s['events'] if 'one new picture' in str(e)) + ' ' + why)]
        self.assertEqual(len(d), 2, (s['events'], why)); return d

    def test_leg_2_sees_the_waist_as_it_is(self):
        why, s, rows = self.replay('--leg1-as-run'); d = self.shelf(s, why)
        for believed, true, old in zip(d, self.TRUE, self.OF_R2): self.assertLess(abs(believed - true), self.NEAR_MM); self.assertGreater(old - believed, 5.)
        self.assertGreater(rows[-1, 0], 57.); self.assertGreater(np.isfinite(rows[:, 13:21]).all(1).sum(), 16000); self.assertEqual(self.differs(rows).size, 0)      # and everything else is as in the run, to its end

    def differs(self, rows):
        """Times (s) at which a torque of legs or arm is not that of the run, bit by bit, without tolerance."""
        with np.load(RECORD + '/insert_inputs.npz') as z: t, legs, arm = z['t'][:, 0], z['out_legs'], z['out_arm']
        at = np.round((rows[:, 0] - t[0]) * 1000).astype(int); self.assertTrue(np.allclose(t[at], rows[:, 0], atol=1e-9)); same = lambda a, b: ((a == b) | (np.isnan(a) & np.isnan(b))).all(1)
        return rows[~(same(rows[:, 1:13], legs[at]) & same(rows[:, 13:21], arm[at])), 0]

    def of_slot(self, slot):
        """The same record with another source slot in its order: links to the files, only order.json is new."""
        d = Path(tempfile.mkdtemp(prefix='run_b_record_%s_' % slot, dir=os.environ.get('TMPDIR')))
        for f in Path(RECORD).iterdir():
            if f.name != 'order.json': (d / f.name).symlink_to(f)
        o = json.loads((Path(RECORD) / 'order.json').read_text()); self.assertEqual(o['order']['source'], 'S15'); o['order']['source'] = slot; (d / 'order.json').write_text(json.dumps(o)); return d

    def test_the_slot_comes_from_the_order_of_the_record(self):
        """S13: the same part shape, so every torque is that of the run, bit by bit; only the name differs. S14 is refused. A slot fixed in the replay fails here."""
        rc, o, out, text = RR.as_started(self.of_slot('S14'), SETTINGS, self.folder, self.design, '--recorded'); self.assertTrue(o is None or not o['summary'], text[-500:]); self.assertRegex(text + ('' if o is None else str(o['reason'])), 'S13 or S15 .got S14')
        rc, o, out, text = RR.as_started(self.of_slot('S13'), SETTINGS, self.folder, self.design, '--recorded', '--leg1-as-run'); self.assertIsNotNone(o, text[-2500:]); self.assertEqual((o['summary']['held_part'], o['summary']['errors']), ('part_S13', []))
        rows = np.load(out.replace('.json', '.npz'))['rows']; self.assertGreater(rows[-1, 0], 57.); self.assertEqual(self.differs(rows).size, 0)

    def test_where_new_and_old_code_part(self):
        """The program as it is now. It decides differently for the first time with the corrected path of leg 1: up to its row 0 every torque is that of the run."""
        why, s, rows = self.replay(); leg1, = [x for x in s['played'] if x['seg'] == 'leg1']; d = self.differs(rows)
        print('first other torque at %.3f s, row 0 of leg 1 at %.3f s; end: %s' % (d[0], leg1['t0'], why)); self.assertGreaterEqual(d[0], leg1['t0'] - 1e-9); self.assertLess(d[0], leg1['t0'] + 1.5)

    def test_planted_old_joints_in_leg_2(self):
        """The error of r2 planted again. The numbers of r2 come back, so the replay on the record finds this kind of error."""
        why, s, _ = self.replay('--leg1-as-run', '--old-joints', '2'); self.assertTrue(np.allclose(self.shelf(s, why), self.OF_R2, atol=.006))

    def test_planted_old_joints_in_leg_1(self):
        """Leg 1 with the joints of the plan passes the drift rule (27.0 mm believed). The comparison before row 0 refuses it."""
        why, s, _ = self.replay('--old-joints', '1'); self.assertRegex(why, r'leg 1 not started: the robot does not stand as the planner took it: .*waist_pitch_joint 4\.7\d mrad \(limit 1\.0\)'); self.assertEqual([x['seg'] for x in s['played']], ['stage1'])


@unittest.skipUnless(RECORD and SETTINGS, 'needs TRIM_RUN_B_RECORD and TRIM_RUN_B_RECORD_ENV')
class RecordedCorrection(unittest.TestCase):
    """The real planner in the assembled parts, one correction of leg 1 with the inputs of picture 2 of r2: does each measured joint arrive in the distances?"""
    def test_waist_roll_and_pitch_of_the_picture_reach_leg_1(self):
        from . import insert_cont as IC, motion, run_b_assembly as RA, run_b_start_check as SC
        env = dict(x.split('=', 1) for x in Path(SETTINGS).read_text().split('\0') if '=' in x); env.update(TRIM_LEG_LOAD='0', TRIM_RUN_B_DRIFT_A_MM='2.5', TRIM_RUN_B_DRIFT_B_MM_S='2', TRIM_RUN_B_BODY_MOTION_MM='1,1,1;1,1,1', TRIM_RUN_B_ARM_LAG_MM='0.5,0.1,0.8', TRIM_RUN_B_TURN='-0.259,0.598,0.758;0.150,0.056,0.008;2.7,6.0;0.0', TRIM_RUN_B_TURN_SOURCE='truth:' + '0' * 64, TRIM_RUN_B_LATE_PICTURE='off', TRIM_RUN_B_SLOTS_S='1.0,1.0,6.0', TRIM_RUN_B_CPUS=','.join(str(k) for k in sorted(os.sched_getaffinity(0))))
        with tempfile.TemporaryDirectory() as d:
            design, order, library, dock = SC.policy_side(RECORD, d); cand, = [c for c in library['candidates'] if c['id'] == 'part1-83-66784-c80']; arm, cont = motion._Arm(design), SC.Cont(); kp, kd, lim = IC.arm_gains(arm.m, arm)
            live = RA.start(cont, arm.m, design, order['source'], dock, dict(cand, T_world_hand=[]), (kp, kd), lim, env=env, turn_kinds=RR.OLD_KINDS); self.assertIsNotNone(live, cont.end); p = live.p
            with open(RECORD + '/insert_log.json') as f: b = json.load(f)['run_b']
            with np.load(RECORD + '/insert_inputs.npz') as z: t, J, A = z['t'][:, 0], z['joints'], z['attitude']
            at = lambda x: int(np.argmin(np.abs(t - x))); rec, e = b['rest_record'], b['estimates'][0]; p['base_anchor'](rec, J[at(rec['t'])], A[at(rec['t'])])
            path = p['plan'](p['plan_state'](p['stage1'], rec, J[at(34.062)], A[at(34.062)]), np.array(b['first_estimate'])); now = p['posture'](J[at(e['t_picture'])]); from . import slot_plan as SP

            def shelf(**planted):
                """Part to shelf at row 0, the pose at the picture (mm), as the planner has it."""
                r = p['correct'](path, e['base_shift'], np.array(e['W']), e['t'], leg=1, t_start=e['t'] + 1., posture=dict(t=e['t_picture'], joints={k: v + planted.get(k, 0.) for k, v in now.items()}))['path']
                self.assertAlmostEqual(float(r['lean_rows'][0]), now['waist_roll_joint'] + planted.get('waist_roll_joint', 0.), places=12)
                # the same distance without the planner: kinematics of the policy's model, corners of the part against the box of the shelf plate
                m = arm.m; q = np.zeros(m.nq); q[:3], q[3:7] = r['pelvis_pos'], r['pelvis_quat']; free = dict(now, **{k: now[k] + v for k, v in planted.items()}); free.update(zip(IC.PATH_JOINTS, r['q'][0]))
                for k, v in free.items(): q[m.joint(k).qposadr[0]] = v
                h = mj.MjData(m); h.qpos[:] = q; mj.mj_kinematics(m, h); w = m.body('right_wrist_yaw_link').id; X = (path['path']['cad'].hull @ np.array(e['W'])[:3, :3].T + np.array(e['W'])[:3, 3]) @ h.xmat[w].reshape(3, 3).T + h.xpos[w]
                low, high = path['path']['cad'].slot['target_row1_shelf']; box = 1e3 * float(np.linalg.norm(np.maximum(np.maximum(low - X, X - high), 0.), axis=1).min())
                return SP.raw_distances(path['path']['geo'], dict(r, cad=path['path']['cad']), [0])['part_z-'], box
            all_ = dict(measured=shelf(), roll=shelf(waist_roll_joint=-2.6e-3), pitch=shelf(waist_pitch_joint=8e-3))
        print('part to shelf at picture 2, planner / kinematics alone (mm): ' + '; '.join('%s %.2f / %.2f' % ((k,) + v) for k, v in all_.items()))
        for planner, alone in all_.values(): self.assertLess(abs(planner - alone), .1)
        self.assertGreater(abs(all_['roll'][0] - all_['measured'][0]), .2); self.assertGreater(abs(all_['pitch'][0] - all_['measured'][0]), 3.); self.assertLess(abs(all_['measured'][0] - 55.11), 1.5)      # true 55.11 mm; the estimates of body and part are off by about 1 mm each


class GripOfTheRecord(unittest.TestCase):
    def test_last_row_from_the_library(self):
        """Rows before the gate, library, then the estimate of a rest run, or a refused estimate (the library value stays); and a record without any library row."""
        W = np.array([np.eye(4) * k for k in range(1, 6)]).reshape(5, 16); W[0] = np.nan; lib = 'library prior (W source: library prior; no dock estimate yet)'
        for source, row in ((['none', lib, lib, 'dock in-hand estimate', 'dock in-hand estimate'], 2), (['none', lib, lib, lib, 'library prior (W source: library prior; dock estimate refused: ambiguous)'], 4)):
            np.testing.assert_array_equal(RR.library_pose(W, np.array(source)), W[row].reshape(4, 4))
        with self.assertRaisesRegex(ValueError, 'no row of the recorded run'): RR.library_pose(W, np.array(['none'] * 3 + ['dock in-hand estimate'] * 2))
        for n in (0, 4, 6):      # one source missing or one too many: the row would be a wrong one
            with self.assertRaisesRegex(ValueError, 'the record has 5 part poses and %d names' % n): RR.library_pose(W, np.array([lib] * n))


if __name__ == '__main__':
    unittest.main()
