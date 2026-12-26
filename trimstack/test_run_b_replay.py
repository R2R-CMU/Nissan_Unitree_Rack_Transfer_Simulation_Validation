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

        def both(f):
            d = types.SimpleNamespace(p=dict(correct=correct, rack_check=f), rack_checks=[], W=W0.copy()); d._timed = lambda *a: run_b_live.RunBLive._timed(d, *a); return run_b_live.RunBLive._correct_and_check(d, 1., 1, picture)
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

    def test_recorded_choice_needs_a_recorded_run(self):
        args = ['run', '/nowhere/out.json', '--template', __file__, '--stage1', __file__, '--entry', __file__, '--odometry', '0', '0', '--picture-after', '1', '--stop-picture-after', '.5', '--drift-a', '2', '--drift-b', '2', '--body-motion', '1,1,1;1,1,1', '--arm-lag', '.5,.1,.8', '--turn=-1,0,0;0,0,0;3,6;0', '--turn-source=truth:0', '--late-picture=off', '--slots-s=1.0,1.0,6.0', '--choices', 'log.json']
        with contextlib.redirect_stderr(io.StringIO()) as err, mock.patch.dict(os.environ, {'TRIM_ROOT': 'x'}), mock.patch.object(RR, 'replay', return_value='done') as run:
            with self.assertRaises(SystemExit): RR.main(args + ['--later-W', 'd'])
            self.assertIn('--choices need --recorded', err.getvalue()); run.assert_not_called(); self.assertEqual(RR.main(args + ['--recorded']), 0); self.assertEqual(run.call_args.args[0].choices, os.path.abspath('log.json')); run.reset_mock()
            with self.assertRaises(SystemExit): RR.main(args + ['--recorded', '--timing', '1'])
            self.assertIn('--choices is not for --timing', err.getvalue()); run.assert_not_called()

    def test_exit_code(self):
        base = ['run', '/nowhere/out.json', '--template', __file__, '--stage1', __file__, '--entry', __file__, '--later-W', 'd', '--odometry', '0', '0', '--picture-after', '1', '--stop-picture-after', '.5', '--drift-a', '2', '--drift-b', '2', '--body-motion', '1,1,1;1,1,1', '--arm-lag', '.5,.1,.8', '--turn=-1,0,0;0,0,0;3,6;0', '--turn-source=truth:0', '--late-picture=off', '--slots-s=1.0,1.0,6.0']
        for state, code in (('done', 0), ('refused', 1), (None, 1)):
            with mock.patch.object(RR, 'replay', return_value=state), mock.patch.dict(os.environ, {'TRIM_ROOT': 'x'}):
                self.assertEqual(RR.main(base), code)

    def test_template_is_optional(self):
        """Without --template: no file, a provider that refuses, and the variable is not in the environment, also when the caller has it. With it: file and hash as before."""
        from . import insert_arm as IA
        base = ['run', '/nowhere/out.json', '--stage1', __file__, '--entry', __file__, '--recorded', '--odometry', '0', '0', '--picture-after', '1', '--stop-picture-after', '.5', '--drift-a', '2', '--drift-b', '2', '--body-motion', '1,1,1;1,1,1', '--arm-lag', '.5,.1,.8', '--turn=-1,0,0;0,0,0;3,6;0', '--turn-source=truth:0', '--late-picture=off', '--slots-s=1.0,1.0,6.0']
        with tempfile.TemporaryDirectory() as d:
            f = os.path.join(d, 'path.npz'); np.savez(f, posture_names=np.array(['a']), posture_values=np.array([1.]))
            for more, want in (([], None), (['--template', f], f)):
                seen = []
                with mock.patch.object(RR, 'replay', side_effect=lambda a: seen.append((a.template, os.environ.get('TRIM_INSERT_CONSTANT_TEMPLATE'))) or 'done'), mock.patch.dict(os.environ, TRIM_ROOT='x', TRIM_INSERT_CONSTANT_TEMPLATE='/of/the/caller.npz'): self.assertEqual(RR.main(base + more), 0)
                self.assertEqual(seen, [(want, want)])
            self.assertEqual(RR.path_of(None), (IA.NO_TEMPLATE, IA.no_path)); got = RR.path_of(f); self.assertEqual(got[0], RR.sha(f)); self.assertTrue(got[1].name.startswith('constant'))
        calls = [n for n in ast.walk(ast.parse(Path(RR.__file__).read_text())) if isinstance(n, ast.Call) and ast.unparse(n.func) in ('path_of', 'IA.constant_provider')]; self.assertEqual(sorted(ast.unparse(n) for n in calls), ['IA.constant_provider(template)', 'path_of(a.template)'])      # the replay takes both from there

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


class Started(unittest.TestCase):
    """as_started: what the settings file of a run gives to the replay in its own process. Nothing is started here."""
    TODAY = ('PATH', 'HOME', 'TRIM_ROOT', 'TRIM_MODELS', 'MUJOCO_GL', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'NUMPY_MADVISE_HUGEPAGE', 'LD_LIBRARY_PATH')      # given to every replay since r2
    OLD = dict({k: 'x' for k in TODAY}, **RR.FIXED, TRIM_PLACE_SUPPORTED_RELEASE='1', SHELL='x', TRIM_RUN_B_CPUS='0-15', TRIM_INSERT_CONSTANT_TEMPLATE='t', TRIM_RUN_B_STAGE1='s', TRIM_RUN_B_ENTRY='e', TRIM_RUN_B_PICTURE_AFTER_S='0.5', TRIM_RUN_B_STOP_PICTURE_AFTER_S='0.5')      # as r1 and r2
    PICK = dict(carry={'DEST_FIT_IMU_YAW', 'dest_fit_attitude'}, inhand_calibration={'load_calibration'}, job={'read', 'save'}, navigation={'DEST_POST', 'GAP_HI', 'gap_edge'}, policy={'Sample', 'cad_path'}, run_b_pictures={'Pictures'}, transfer_place={'PLACE_BASE_Z', 'imu_roll_pitch'})      # modules of the pick and the walk, and what run B takes from them: of these only DEST_FIT_IMU_YAW depends on a setting, one of FIXED. A further name has to be looked at before it stands here
    WRITTEN = {'TRIM_RUN_B_STAND_LOG'}      # the only name of a file to write that a played module reads. A setting that is called an output would no longer reach the replay
    GATE = 'run B rest: gate open at 30.461 s; policy attitude at the gate (wxyz) [0.99345, -0.003137, 0.000937, 0.114224]; odometry_xy [-0.4351, 0.0839]%s; b_range 0.4351; depth 540x960\n'      # as f1 printed it; f2 has "(y from the leg load)" after the numbers

    def start(self, *more, log=None, stand_only=False, **names):
        """Environment and arguments that the replay would get. log: the log of the run (run_b), or bytes for the whole file; without it the comparison with the log is left out here."""
        with contextlib.ExitStack() as st, tempfile.TemporaryDirectory() as f, mock.patch('subprocess.run', return_value=types.SimpleNamespace(returncode=0, stdout='', stderr='')) as run:
            (Path(f) / 'run.stdout').write_text('other line\n' + self.GATE % '' + 'insert feet-flat gate open at 30.461 s\n'); s = Path(f) / 'settings'; s.write_text('\0'.join('%s=%s' % x for x in dict(self.OLD, **names).items()) + '\0'); self.calls = run
            if log is None: st.enter_context(mock.patch.object(RR, 'other_than_logged', lambda *a: ''))
            else: (Path(f) / 'run').mkdir(); st.enter_context(mock.patch.object(RR, 'sha', lambda f: '0' * 64)); (Path(f) / 'run/insert_log.json').write_bytes(log if isinstance(log, bytes) else json.dumps(dict(run_b=log)).encode())
            RR.as_started(Path(f) / 'run', s, f, 'design', *more, stand_only=stand_only); env = dict(run.call_args.kwargs['env']); self.assertEqual(env.pop('TMPDIR'), f); return env, run.call_args.args[0]

    def test_a_run_like_r2_gets_one_name_more_than_before(self):
        """r1 and r2 name one of them, TRIM_PLACE_SUPPORTED_RELEASE: the ten names of before and this one, no further argument. What the caller has in its own environment does not count."""
        with mock.patch.dict(os.environ, TRIM_LEFT_ARM_TERM='1'): env, args = self.start('--recorded')
        self.assertEqual(env, dict({k: 'x' for k in self.TODAY}, TRIM_PLACE_SUPPORTED_RELEASE='1')); self.assertEqual(args[-3:], ['--arm-lag', '1e-9,1e-9,1e-9', '--recorded']); self.assertFalse([a for a in args if a.split('=')[0] in RR.ARGUMENTS.values()])

    def test_the_replay_gets_what_the_run_had(self):
        """Names of run B reach the replay with their values, those with an argument of their own as that argument, before the arguments of the caller; files of the run, and settings of the pick and the walk do not."""
        had = dict({n: 'v%d' % i for i, n in enumerate(RR.TAKEN)}, TRIM_LEFT_ARM_TERM='1'); as_argument = {n: 'w%d' % i for i, n in enumerate(RR.ARGUMENTS)}; others = {n: 'z' for n in RR.OUTPUTS + RR.NOT_PLAYED}
        env, args = self.start('--recorded', '--stop-lift', '0', **had, **as_argument, **others); self.assertEqual(env, dict({k: 'x' for k in self.TODAY}, **had))
        i = args.index('--recorded'); self.assertEqual(args[i - len(as_argument):i], ['%s=%s' % (RR.ARGUMENTS[n], v) for n, v in as_argument.items()]); self.assertEqual(args[i:], ['--recorded', '--stop-lift', '0'])

    # Every setting that a registration names, each with a value of its own: none is the default of the program, the old value that as_started puts in, or the value of a neighbour. LOGGED: the log of such a run, written down by hand. OTHER: a second value for each
    OWN = dict(TRIM_REST_EDGE_WINDOW='pelvis', TRIM_LEG_LOAD='1', TRIM_LEFT_ARM_TERM='1', TRIM_LEG_FORCES='all', TRIM_RUN_B_GRIP_WATCH='1', TRIM_RUN_B_GRIP_MOVED='print', TRIM_RUN_B_DRIFT_A_MM='1.6', TRIM_RUN_B_DRIFT_B_MM_S='2.4', TRIM_RUN_B_BODY_MOTION_MM='1.1,0.2,1.3;2.1,1.2,1.7', TRIM_RUN_B_ARM_LAG_MM='0.71,0.31,1.01', TRIM_RUN_B_MOVED_PART_MM='0.9', TRIM_RUN_B_RACK_CHECK='refuse:2.0,1.2;2.9,2.0,2.9;4.5,1.5',
               TRIM_RUN_B_GOAL_BODY='1', TRIM_RUN_B_STOP_LIFT_MM='6', TRIM_WAIST_LAW='diff', TRIM_RUN_B_REST_HEIGHT='legs', TRIM_RUN_B_REST_STILL='1', TRIM_RUN_B_PICTURE_AFTER_S='2.5', TRIM_RUN_B_STOP_PICTURE_AFTER_S='0.8', TRIM_RUN_B_CPUS='0-3', TRIM_RUN_B_CAP_S='85', TRIM_RUN_B_LATE='refuse',
               TRIM_RUN_B_TURN='0.6,0.0,0.8;0.15,0.05,-0.004;2.9,6.1;-0.0008', TRIM_RUN_B_TURN_SOURCE='own_pictures:' + '4' * 64, TRIM_RUN_B_LATE_PICTURE='2.4;5.1,5.9', TRIM_RUN_B_SLOTS_S='1.5,1.1,7.0')
    LOGGED = dict(edge_window=dict(setting='pelvis', used='pelvis'), leg_load='1', left_arm_term=True, leg_forces='all', leg_law=dict(left_arm_term=True, forces='all'), grip_watch=dict(ticks=7), grip_moved=dict(setting='print'), drift_rule=dict(a_mm=1.6, b_mm_s=2.4, body_mm=[[1.1, .2, 1.3], [2.1, 1.2, 1.7]], lag_mm=[.71, .31, 1.01]), part_limit_mm=.9, rack_check=dict(setting='refuse:2.0,1.2;2.9,2.0,2.9;4.5,1.5'),
                  goal_choice=dict(body=True, lift_mm=6.), waist_law='diff', rest_rules=dict(height='legs', still=True, wait_s=5.), waits=dict(picture_after_s=2.5, stop_picture_after_s=.8), processors=[0, 1, 2, 3], cap_s=85., late='refuse', turn=dict(axis=[.6, 0., .8], point_m=[.15, .05, -.004], deg=[2.9, 6.1], shift_m=-.0008, source='own_pictures:' + '4' * 64),
                  late_picture=dict(setting=dict(check_s=2.4, shift_mm=5.1, turn_deg=5.9)), slots=dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1500, CORRECT_LEG2_TICKS=1100), before_stage1_s=7.)
    OTHER = dict(TRIM_REST_EDGE_WINDOW=('floor', 'edge_window'), TRIM_LEG_LOAD=('0', ''), TRIM_LEFT_ARM_TERM=('0', 'left_arm_term'), TRIM_LEG_FORCES=('stage1', 'leg_forces'), TRIM_RUN_B_GRIP_WATCH=('0', 'grip_watch'), TRIM_RUN_B_GRIP_MOVED=('refuse', 'grip_moved'), TRIM_RUN_B_DRIFT_A_MM=('1.7', 'drift'), TRIM_RUN_B_DRIFT_B_MM_S=('2.5', 'drift'), TRIM_RUN_B_BODY_MOTION_MM=('1.1,0.2,1.4;2.1,1.2,1.7', 'drift'), TRIM_RUN_B_ARM_LAG_MM=('0.71,0.31,1.02', 'drift'),
                 TRIM_RUN_B_MOVED_PART_MM=('0.8', 'part_limit_mm'), TRIM_RUN_B_RACK_CHECK=('log', 'rack_check'), TRIM_RUN_B_GOAL_BODY=('0', 'goal_choice'), TRIM_RUN_B_STOP_LIFT_MM=('5', 'goal_choice'), TRIM_WAIST_LAW=('off', 'waist_law'), TRIM_RUN_B_REST_HEIGHT=('fixed', 'rest_rules'), TRIM_RUN_B_REST_STILL=('0', 'rest_rules'), TRIM_RUN_B_PICTURE_AFTER_S=('2.4', 'waits'),
                 TRIM_RUN_B_STOP_PICTURE_AFTER_S=('0.7', 'waits'), TRIM_RUN_B_CPUS=('0-1', ''), TRIM_RUN_B_CAP_S=('90', 'cap_s'), TRIM_RUN_B_LATE=('mark', ''), TRIM_RUN_B_TURN=('0.6,0.0,0.8;0.15,0.05,-0.004;2.9,6.0;-0.0008', 'turn'), TRIM_RUN_B_TURN_SOURCE=('own_pictures:' + '5' * 64, 'turn'), TRIM_RUN_B_LATE_PICTURE=('off', 'late_picture'), TRIM_RUN_B_SLOTS_S=('1.5,1.1,6.0', 'slots'))
    OLD_LOG = dict(waits=dict(picture_after_s=.5, stop_picture_after_s=.5), slots=dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1000, CORRECT_LEG2_TICKS=1000), processors=list(range(16)), late='refuse')      # of r1 and r2: nothing else about a setting

    def test_every_setting_reaches_the_replay(self):
        """A run with settings like those of f2, every registered name with a value of its own: through as_started, its arguments and the real main() up to the replay itself. There every name has the value of the run; only what the replay has of its own is another one: late results marked, no leg load, its own processors."""
        self.assertEqual((set(self.OWN), set(self.OTHER)), (set(run_b_live.REGISTERED),) * 2); self.assertEqual([k for k, v in self.OWN.items() if v in (self.OTHER[k][0], RR.UP_TO_F1.get(k), '')], [])
        env, args = self.start('--recorded', log=self.LOGGED, **self.OWN); self.assertFalse([x for x in args if 'old-values' in x]); seen = {}; first = args.index('trimstack.run_b_replay') + 1
        with mock.patch.dict(os.environ, env, clear=True), mock.patch.object(RR, 'sha', lambda f: '0' * 64), mock.patch.object(RR, 'replay', lambda a: seen.update(os.environ, note=RR.old_note(a)) or 'done'): self.assertEqual(RR.main(args[first:]), 0)
        self.assertEqual({k: seen.get(k) for k in self.OWN}, dict(self.OWN, TRIM_RUN_B_LATE='mark', TRIM_LEG_LOAD='0', TRIM_RUN_B_CPUS=','.join(str(k) for k in sorted(os.sched_getaffinity(0))))); self.assertEqual(seen['note'], {})

    def test_settings_of_another_run_are_refused(self):
        """The settings file has to be that of the run: one other value in it, and the replay does not start, with the name of the setting. Late results, leg load and processors may differ. The same with the value left out."""
        for k, (v, name) in self.OTHER.items():
            more = {'TRIM_RUN_B_REST_STILL': '0'} if k == 'TRIM_RUN_B_REST_HEIGHT' else {'TRIM_RUN_B_REST_HEIGHT': 'fixed'} if k == 'TRIM_RUN_B_REST_STILL' else {}
            with self.subTest(k, value=v):
                if not name: self.start('--recorded', log=self.LOGGED, **dict(self.OWN, **{k: v})); self.assertTrue(self.calls.called); continue
                with self.assertRaisesRegex(ValueError, 'do not belong together: (.*; )?%s: settings file .*, log of the run ' % name): self.start('--recorded', log=self.LOGGED, **dict(self.OWN, **more, **{k: v}))
                self.assertFalse(self.calls.called)
            if name and k not in ('TRIM_RUN_B_PICTURE_AFTER_S', 'TRIM_RUN_B_STOP_PICTURE_AFTER_S'):      # these two are needed at every start
                with self.subTest(k, value='left out'), self.assertRaisesRegex(ValueError, 'do not belong together: '): self.start('--recorded', log=self.LOGGED, **{x: y for x, y in self.OWN.items() if x != k})
        for log, why in ((b'{}', 'no log of run B in run/insert_log.json .KeyError'), (b'no json', 'no log of run B'), (b'{"run_b": null}', 'no log of run B'), ({k: v for k, v in self.LOGGED.items() if k != 'waits'}, 'does not name waits')):
            with self.subTest(why), self.assertRaisesRegex(ValueError, 'do not belong together: .*' + why): self.start('--recorded', log=log, **self.OWN)
        with mock.patch.object(Path, 'read_text', side_effect=OSError), self.subTest('no file'): self.assertIn('no log of run B', RR.other_than_logged('run', {}, {}, []))

    def test_only_the_stand_of_a_run_without_run_b(self):
        """A dry run up to the stand has no settings of run B: the caller has to say so, then the settings of another start are taken and the result names it. Not with --recorded, not with a run that has a run B, not without a log that can be read."""
        _, args = self.start('--render', '1', log=b'{"rows": 1}', stand_only=True, **self.OWN); a = RR.arguments().parse_args(args[args.index('trimstack.run_b_replay') + 1:]); self.assertEqual(RR.old_note(a), dict(settings_of='another start: this run has no run B of its own')); self.assertTrue(self.calls.called)
        _, args = self.start('--recorded', log=self.LOGGED, **self.OWN); self.assertNotIn('--other-start', args)
        for more, log in ((('--recorded',), b'{"rows": 1}'), (('--render', '1'), self.LOGGED), (('--render', '1'), b'{"run_b": null}'), (('--render', '1'), b'no json')):
            with self.subTest(more=more, log=str(log)[:20]), self.assertRaises(ValueError): self.start(*more, log=log, stand_only=True, **self.OWN)
            self.assertFalse(self.calls.called)

    def test_the_window_of_the_rest_fit_is_that_of_the_run(self):
        """A recorded replay reads it from the log of the run: another window in this program is an error by name. Not named: floor."""
        for log, used, ok in (({}, 'floor', True), ({}, 'pelvis', False), (dict(edge_window=dict(setting='pelvis', used='pelvis')), 'pelvis', True), (dict(edge_window=dict(setting='pelvis', used='pelvis')), 'floor', False), (dict(edge_window=dict(setting='pelvis', used='floor')), 'floor', False)):
            with self.subTest(log=log, used=used), tempfile.TemporaryDirectory() as f, mock.patch.object(run_b_live.rest_pose, 'EDGE_WINDOW', used):
                (Path(f) / 'insert_log.json').write_text(json.dumps(dict(run_b=log)))
                for recorded in (True, False):      # with the pictures of the record and without
                    a = types.SimpleNamespace(run=f, recorded=recorded, other_start=False)
                    if ok: RR.same_window(a)
                    else:
                        for call in (RR.same_window, RR.replay): self.assertRaisesRegex(ValueError, 'TRIM_REST_EDGE_WINDOW: .* in the log of the run, this program has ' + used, call, a)      # the replay asks before it loads anything: this folder has no record at all
                if not ok: RR.same_window(types.SimpleNamespace(run=f, recorded=False, other_start=True))
        with tempfile.TemporaryDirectory() as f, mock.patch.object(run_b_live.rest_pose, 'EDGE_WINDOW', 'pelvis'):      # a run without a run B names no window; with --recorded there is nothing to replay
            (Path(f) / 'insert_log.json').write_text('{}'); RR.same_window(types.SimpleNamespace(run=f, recorded=False, other_start=False))
            for text, recorded in (('{}', True), ('{"run_b": {"error": "record not written: x"}}', True), ('{"run_b": {"error": "record not written: x"}}', False)):      # no record of run B, or one that only says why there is none: not floor
                with self.subTest(text, recorded=recorded), mock.patch.object(run_b_live.rest_pose, 'EDGE_WINDOW', 'floor'): (Path(f) / 'insert_log.json').write_text(text); self.assertRaisesRegex(ValueError, 'TRIM_REST_EDGE_WINDOW: insert_log.json of the run has no usable record of run B', RR.same_window, types.SimpleNamespace(run=f, recorded=recorded, other_start=False))

    def test_a_log_that_does_not_name_a_setting(self):
        """Up to r2 the log names only waits, slots, late results and processors: the rest cannot be compared, but a settings file that names such a setting is not the one of this run. The old values that are put in are named, in the arguments and in the result; for f1 and m1 only those of turn, late picture and slots."""
        drift = RR.LATER['drift_rule']; f1 = {k: v for k, v in self.LOGGED.items() if k not in ('edge_window', 'leg_load', 'left_arm_term', 'leg_forces', 'leg_law', 'grip_watch', 'grip_moved', 'turn', 'late_picture', 'before_stage1_s')}; f1['slots'] = self.OLD_LOG['slots']; names = {k: v for k, v in self.OWN.items() if k not in ('TRIM_REST_EDGE_WINDOW', 'TRIM_LEG_LOAD', 'TRIM_LEFT_ARM_TERM', 'TRIM_LEG_FORCES', 'TRIM_RUN_B_GRIP_WATCH', 'TRIM_RUN_B_GRIP_MOVED', *RR.UP_TO_F1)}
        for log, had, old in ((self.OLD_LOG, {}, (*drift, *RR.UP_TO_F1)), (f1, names, tuple(RR.UP_TO_F1))):
            with self.subTest(old=len(old)):
                _, args = self.start('--recorded', log=log, **had); self.assertEqual([x for x in args if x.startswith('--old-values')], ['--old-values=' + ','.join(old)]); a = RR.arguments().parse_args(args[args.index('trimstack.run_b_replay') + 1:]); self.assertEqual(RR.old_note(a), dict(old_values='not named by the run, the old values were put in: ' + ', '.join(old)))
        self.assertEqual(Path(RR.__file__).read_text().count('\n    s.update(old_note(a))\n'), 1)      # the one place that writes the result, for every kind of replay
        for k in [n for x in RR.LATER.values() for n in x]:
            with self.subTest(k), self.assertRaisesRegex(ValueError, 'do not belong together: %s in the settings file, not in the log of the run' % k): self.start('--recorded', log=self.OLD_LOG, **{k: self.OWN[k]})
        for k in ('TRIM_REST_EDGE_WINDOW', 'TRIM_LEFT_ARM_TERM', 'TRIM_LEG_FORCES', 'TRIM_RUN_B_GRIP_WATCH', 'TRIM_RUN_B_GRIP_MOVED', 'TRIM_RUN_B_LATE_PICTURE', 'TRIM_RUN_B_SLOTS_S'):      # not named in the log: this run had none, or the old value
            with self.subTest(k), self.assertRaisesRegex(ValueError, 'do not belong together: .*settings file .*, log of the run '): self.start('--recorded', log=self.OLD_LOG, **{k: self.OWN[k]})
        with self.assertRaisesRegex(ValueError, 'do not belong together: turn: settings file .*, log of the run None'): self.start('--recorded', log=self.OLD_LOG, **{k: self.OWN[k] for k in ('TRIM_RUN_B_TURN', 'TRIM_RUN_B_TURN_SOURCE')})

    def test_empty_text_stays_empty_text(self):
        """TRIM_LEG_FORCES with empty text is refused by the live program: it reaches the replay as it was in the run and is not dropped or read as off."""
        env, _ = self.start('--recorded', TRIM_LEG_FORCES=''); self.assertEqual(env['TRIM_LEG_FORCES'], '')
        from .run_b_parts import forces_setting
        with self.assertRaisesRegex(ValueError, 'must be off, stage1 or all'): forces_setting(env)

    def test_the_insert_template_only_of_a_run_that_names_one(self):
        """Runs up to f2 name the file; a run after them names none, and its replay gets no --template."""
        n = 'TRIM_INSERT_CONSTANT_TEMPLATE'; args = self.start('--recorded')[1]; self.assertEqual(args[args.index('--template') + 1], self.OLD[n])
        with mock.patch.object(Started, 'OLD', {k: v for k, v in self.OLD.items() if k != n}): self.assertNotIn('--template', self.start('--recorded')[1])

    def test_an_unknown_name_is_refused(self):
        for n in ('TRIM_RUN_B_FORCES', 'TRIM_LEFT_ARM_TERN', 'TRIM_NEW'):
            with self.subTest(n), self.assertRaisesRegex(ValueError, 'does not know what to do with %s ' % n): self.start(**{n: '1'})
            self.assertFalse(self.calls.called)

    def test_a_run_with_another_fixed_value_is_refused(self):
        """What the replay sets itself has to be what the run had, also where the run does not name it; entry and stage 1 have to be the files of the run."""
        for n, v in RR.FIXED.items():
            with self.subTest(n), self.assertRaisesRegex(ValueError, 'does not follow: %s: run 7, replay %s$' % (n, v)): self.start(**{n: '7'})
            self.assertFalse(self.calls.called)
        with mock.patch.dict(self.OLD): del self.OLD['TRIM_INSERT_BLEND_S']; self.assertRaisesRegex(ValueError, 'TRIM_INSERT_BLEND_S: run None, replay 0.05', self.start)
        with mock.patch.object(RR, 'sha', lambda f: 'sum of ' + f):
            for n, f in (('TRIM_RUN_B_ENTRY', 'e'), ('TRIM_RUN_B_STAGE1', 's')):
                self.start(**{n + '_SHA256': 'sum of ' + f}); self.assertTrue(self.calls.called)
                with self.subTest(n), self.assertRaisesRegex(ValueError, '%s: run old, file today sum of %s$' % (n, f)): self.start(**{n + '_SHA256': 'old'})
        self.start(PART_KG='0.135'); self.assertRaisesRegex(ValueError, 'PART_KG: run 0.2, replay 0.135$', self.start, PART_KG='0.2')
        for n in ('TRIM_LEG_LOAD', 'TRIM_RUN_B_DEPTH', 'TRIM_RUN_B_LATE'): self.start(**{n: '1'}); self.assertTrue(self.calls.called)

    def test_the_start_position_comes_from_the_record(self):
        """Of the run itself, whatever measured it there. A record without it, or with two, is refused by name; there is no value of another walk."""
        _, args = self.start('--recorded'); i = args.index('--odometry'); self.assertEqual(args[i:i + 3], ['--odometry', '-0.4351', '0.0839']); self.assertNotIn('-0.4886', args)
        with tempfile.TemporaryDirectory() as f:
            run = Path(f) / 'walk'
            for text in (None, '', 'run B rest: gate open at 30.461 s; b_range 0.4351\n', self.GATE.replace('0.0839', 'nan') % '', self.GATE % '' * 2):
                if text is not None: Path(f, 'walk.stdout').write_text(text)
                with self.subTest(text), self.assertRaisesRegex(ValueError, 'names no own position of the walk at the gate, or more than one .[02] in walk.stdout.'): RR.start_position(run)
            Path(f, 'walk.stdout').write_text(self.GATE % ' (y from the leg load)'); self.assertEqual(RR.start_position(str(run) + '/'), ('-0.4351', '0.0839'))

    # The TRIM_ names (without this beginning) that the start script of the live run after f2 sets, all 96, copied from the settings file of its draft. A run with a pick names both settings of the pick, also when they are off
    NEXT_START = ('ARM_VEL_REF CARRY_LOG CARRY_QPLAN CARRY_REF DEST_FIT_IMU_YAW DEST_LOG DEST_RAMP_IN_HOLD DEST_WINDOW_BAND INDEX_CLEAR_DEV INHAND_DOCK_SELECTION INSERT_ARM_PATH INSERT_BLEND_S INSERT_CONT INSERT_KI_ATT INSERT_LOG INSERT_NO_RETARGET INSERT_STAND_S '
                  'INSERT_STATE INSERT_TAKEOVER_H INSERT_X INSERT_Y LEFT_ARM_TERM LEFT_FOLD LEFT_FOLD_THUMB1 LEFT_HOME LEG_FORCES LEG_LOAD MODELS MOVE_TIMEOUT ONE_CONTROLLER ONE_LOG ONE_NEW PART_MONITOR PLACE_LEFT_HOLD PLACE_MEASURED_FINGERS PLACE_REESTIMATE '
                  'PLACE_SUPPORTED_RELEASE RELOOK ROOT RUN_B RUN_B_ARM_LAG_MM RUN_B_BODY_MOTION_MM RUN_B_CAP_S RUN_B_CPUS RUN_B_DEPTH RUN_B_DRIFT_A_MM RUN_B_DRIFT_B_MM_S RUN_B_ENTRY RUN_B_ENTRY_SHA256 RUN_B_GOAL_BODY RUN_B_LATE RUN_B_LATE_PICTURE RUN_B_MOVED_PART_MM '
                  'RUN_B_PICTURE_AFTER_S RUN_B_RACK_CHECK RUN_B_REST_HEIGHT RUN_B_REST_STILL RUN_B_SLOTS_S RUN_B_STAGE1 RUN_B_STAGE1_SHA256 RUN_B_STAND_LOG RUN_B_STOP_LIFT_MM RUN_B_STOP_PICTURE_AFTER_S RUN_B_TURN RUN_B_TURN_SOURCE RUNS STAND_HEADING_HOLD STOP_REPLAN '
                  'TICK_LOG TRANSFER_PLACE TRANSFER_TICKS TRANSIT_CONTINUE TRANSIT_LOG TRANSIT_NOBACK TRANSIT_NOBACK_FLOOR TRANSIT_NOBACK_LEAD TRANSIT_NOBACK_S TRANSIT_RACK_FRAME TRANSIT_RANGE_HOLD TRANSIT_REST_AIM TRANSIT_RH_INWARD TRANSIT_RH_R0 TRANSIT_SPEEDS '
                  'TRANSIT_STAND_HEAD0 TRANSIT_STAND_HEAD_DEG TRANSIT_STOP_FLOOR TRANSIT_STOP_SHIFT TRANSIT_STOP_YAW TRANSIT_TEST TRANSIT_TRIM TRANSIT_TRIM_HI TRANSIT_TRIM_LO TRANSIT_TRIM_TARGET TRUTH_PHASES WAIST_LAW WRIST_FIT')

    def test_every_name_of_the_next_start_is_known(self):
        """Otherwise the record of that run cannot be replayed. TRIM_RELOOK is read by the pick only: the replay starts with it, and does not get it."""
        names = {'TRIM_' + n for n in self.NEXT_START.split()}; self.assertEqual(len(names), 96); self.assertEqual(sorted(names - RR.KNOWN), []); self.assertIn('TRIM_RELOOK', names)
        env, args = self.start(TRIM_RELOOK='0'); self.assertTrue(self.calls.called); self.assertNotIn('TRIM_RELOOK', env); self.assertFalse([a for a in args if 'relook' in a.lower()])

    def test_an_invented_name_is_refused(self):
        for n in ('TRIM_RELOOK_', 'TRIM_RELOO', 'TRIM_INVENTED'):
            with self.subTest(n), self.assertRaisesRegex(ValueError, 'does not know what to do with %s ' % n): self.start(**{n: '0'})
            self.assertFalse(self.calls.called)

    def test_a_run_with_a_switch_of_the_development_bench_is_refused(self):
        """The names come from the guard that keeps them out of every other file; a replay knows none of them."""
        names = self.bench(); self.assertEqual(len(names), 3); self.assertEqual(names & RR.KNOWN, set())
        for n in names:
            with self.subTest(n), self.assertRaisesRegex(ValueError, 'does not know what to do with %s ' % n): self.start(**{n: '1'})
            self.assertFalse(self.calls.called)

    @staticmethod
    def bench():
        from . import test_preshape_guard as G
        return set(re.findall(r"'(TRIM_[A-Z_]+)'", Path(G.__file__).read_text()))

    def test_the_result_says_that_a_replay_has_no_grip_watch(self):
        a = types.SimpleNamespace(leg1_as_run=True, old_joints=[1])
        for on in ('0', '1'):
            with mock.patch.dict(os.environ, TRIM_RUN_B_GRIP_WATCH=on): x = RR.recorded_note(a); self.assertEqual((x.pop('leg1_as_run'), x.pop('old_joints')), (True, [1])); self.assertEqual(['none in this replay' in v for v in x.values()], [True] * int(on))
        self.assertEqual(Path(RR.__file__).read_text().count('recorded_note(a)'), 2)      # its definition and the one place that writes the result

    def test_every_name_of_run_b_is_in_one_group(self):
        """Each name that a module played by the replay reads stands in a group that is not dropped; so a new switch of run B cannot be forgotten here. The groups do not overlap, and what the replay sets itself is really set by it."""
        groups = RR.TAKEN, tuple(RR.ARGUMENTS), RR.ITS_OWN, RR.OUTPUTS, RR.NOT_PLAYED; self.assertEqual(sum(map(len, groups)), len(RR.KNOWN)); here = Path(RR.__file__).parent; todo, read, borrowed = ['run_b_replay'], {}, {}
        while todo:
            m = todo.pop()
            if m in read or m in self.PICK or not (here / (m + '.py')).exists(): continue
            nodes = list(ast.walk(ast.parse((here / (m + '.py')).read_text()))); todo += [a.name.split('.')[1] for n in nodes if isinstance(n, ast.Import) for a in n.names if a.name.startswith('trimstack.')]; self.assertFalse([n for n in nodes if isinstance(n, ast.ImportFrom) and not n.level and (n.module or '').split('.')[0] == 'trimstack'], m); inner = [n for n in nodes if isinstance(n, ast.ImportFrom) and n.level == 1]; todo += [n.module.split('.')[0] for n in inner if n.module] + [a.name for n in inner if not n.module for a in n.names]
            for n in inner:
                for k, x in ([(n.module.split('.')[0], a.name) for a in n.names] if n.module else [(a.name, 'the whole module') for a in n.names]):
                    if k in self.PICK: borrowed.setdefault(k, set()).add(x)
            [borrowed.setdefault(a.name.split('.')[1], set()).add('the whole module') for n in nodes if isinstance(n, ast.Import) for a in n.names if a.name.startswith('trimstack.') and a.name.split('.')[1] in self.PICK]
            names = {n.value for n in nodes if isinstance(n, ast.Constant) and isinstance(n.value, str)} | {n.arg for n in nodes if isinstance(n, ast.keyword) and n.arg}; read[m] = {n for n in names if re.fullmatch('TRIM_[A-Z0-9_]+', n)}
        self.assertEqual(borrowed, self.PICK); read['run_b_replay'] -= set(RR.OUTPUTS + RR.NOT_PLAYED); every = set().union(*read.values()); self.assertGreater(len(read), 25); self.assertGreater(len(every), 45)
        self.assertEqual({n: sorted(m for m in read if n in read[m]) for n in every - set(RR.TAKEN) - set(RR.ARGUMENTS) - set(RR.ITS_OWN) - self.WRITTEN - (self.bench() & read['motion'])}, {}); self.assertEqual(every & set(RR.OUTPUTS), self.WRITTEN)
        with mock.patch.object(RR, 'sha', lambda f: '0' * 64): made = {k for k in RR.settings(mock.MagicMock()) if k.startswith('TRIM_')}
        self.assertEqual(made - set(RR.ITS_OWN) - set(RR.ARGUMENTS), set()); self.assertEqual(set(RR.ITS_OWN) - made, {'TRIM_ROOT', 'TRIM_MODELS', 'TRIM_RUN_B_DEPTH'}); self.assertEqual(set(RR.ARGUMENTS) - made, set())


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
        Path(str(d) + '.stdout').symlink_to(str(RECORD).rstrip('/') + '.stdout')
        o = json.loads((Path(RECORD) / 'order.json').read_text()); self.assertEqual(o['order']['source'], 'S15'); o['order']['source'] = slot; (d / 'order.json').write_text(json.dumps(o)); return d

    def test_the_slot_comes_from_the_order_of_the_record(self):
        """S13: the same part shape, so every torque is that of the run, bit by bit; only the name differs. S14 is refused. A slot fixed in the replay fails here."""
        rc, o, out, text = RR.as_started(self.of_slot('S14'), SETTINGS, self.folder, self.design, '--recorded'); self.assertTrue(o is None or not o['summary'], text[-500:]); self.assertRegex(text + ('' if o is None else str(o['reason'])), 'S13 or S15 .got S14')
        rc, o, out, text = RR.as_started(self.of_slot('S13'), SETTINGS, self.folder, self.design, '--recorded', '--leg1-as-run'); self.assertIsNotNone(o, text[-2500:]); self.assertEqual((o['summary']['held_part'], o['summary']['errors']), ('part_S13', []))
        rows = np.load(out.replace('.json', '.npz'))['rows']; self.assertGreater(rows[-1, 0], 57.); self.assertEqual(self.differs(rows).size, 0)

    def test_the_insert_template_changes_nothing(self):
        """The run named an insert template. Its replay without that name: the same torques, bit by bit, over the whole record. The mark of a late calculation comes from the clock of this machine and is left out."""
        if 'TRIM_INSERT_CONSTANT_TEMPLATE=' not in Path(SETTINGS).read_text(): self.skipTest('the run of this record named no insert template')
        from .run_b_live import TIME_MARK; end = lambda why: re.sub('; ' + TIME_MARK + '[^;]*', '', why); s = Path(self.folder) / 'settings_without'; s.write_text('\0'.join(x for x in Path(SETTINGS).read_text().split('\0') if not x.startswith('TRIM_INSERT_CONSTANT_TEMPLATE='))); self.assertLess(len(s.read_text()), len(Path(SETTINGS).read_text()))
        a = self.replay('--leg1-as-run')
        with mock.patch.dict(globals(), SETTINGS=s): b = self.replay('--leg1-as-run')
        self.assertEqual(end(a[0]), end(b[0])); self.assertGreater(len(a[2]), 0); self.assertEqual((a[2].shape, a[2].tobytes()), (b[2].shape, b[2].tobytes()))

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


STOP_CHILD = '''import os, sys, numpy as np
seg, at, word, fade = sys.argv[1:5]; os.environ.update(TRIM_LEG_FORCES=word, TRIM_LEFT_ARM_TERM='1')
from trimstack import run_b_live as RL, run_b_parts as RP, run_b_replay as RR
step, made, begun = RL.RunBLive.step, RP.PathLaw.__init__, []
if fade == 'without': RP.PathLaw.__init__ = lambda self, *a, **k: made(self, *a, **dict(k, brake_s=None))
def planted(self, t, *a, **k):
    law = self.p['legs']
    if self.track is not None and self.track.seg == seg and self.conn.state != 'refused':
        begun or begun.append(t); there = at != 'largest' and t >= float(at) - 1e-9
        if at == 'largest' and law.seg == seg and t - begun[0] > (RP.BLEND_S + .1 if seg == "stage1" else 0.):      # stage 1: after the smooth start of the law
            L = law.law; row = L._last_ref[1] - L.t0; now = max(abs(np.interp(row, L.t, c)) for c in L.uv.T); there = now > .98 * np.abs(L.uv if seg == 'stage1' else L.uv[law._rows(seg)]).max()
        if there: self.refuse_from_outside('planted stop')
    return step(self, t, *a, **k)
RL.RunBLive.step = planted; sys.argv = ['run_b_replay'] + sys.argv[5:]; sys.exit(RR.main())
'''


@unittest.skipUnless(RECORD and SETTINGS, 'needs TRIM_RUN_B_RECORD and TRIM_RUN_B_RECORD_ENV')
class Stop(unittest.TestCase):
    """A stop of the arm while the leg law counts the forces of the planned movement (TRIM_LEG_FORCES=all, with TRIM_LEFT_ARM_TERM=1): the whole program on the record of a run, body and sensors as they were, real planner, real law. In every part of the path that this record played the run is refused from outside
    at the tick at which these forces are largest. The arm then brakes over run_b_live.STOP_RAMP_S, and the forces fade with the square of its speed (armhold_law._fading). Three replays for each part: with the forces, without them, and, as the control, with the forces but without the fade.
    What this cannot show: the body of the record goes on as it did, it does not answer the other torque. No simulation step. About 2 minutes per replay; the record of r2 has stage 1 and leg 1, that of f2 all three parts."""
    @classmethod
    def setUpClass(cls):
        with np.load(os.path.join(RECORD, 'insert_inputs.npz')) as z: cls.end = float(z['t'][-1, 0])      # last tick of the record, known before any replay starts
        cls.folder, cls.design = tempfile.mkdtemp(prefix='run_b_stop_', dir=os.environ.get('TMPDIR')), shared_design(RECORD)      # results of all replays, about 4 MB each, stay

    def end_text(self, t):
        """How a replay with a stop at t has to end: by the name of the stop after HOLD_AFTER_S, unless the record is shorter than that."""
        return 'FAILED: run B refused by name: planted stop' if t + run_b_live.HOLD_AFTER_S <= self.end + 5e-4 else 'end of the record'

    def stopped(self, seg, at, word, fade='with'):
        """(time of the stop, end text, events, rows of the replay): column 0 time, 1 to 12 leg torque, 13 to 20 arm torque, 21 to 28 target of the arm."""
        real = subprocess.run
        def run(cmd, **k): i = cmd.index('trimstack.run_b_replay'); return real(cmd[:i - 1] + ['-c', STOP_CHILD, seg, at, word, fade] + cmd[i + 1:], **k)
        with mock.patch('subprocess.run', run): rc, o, out, text = RR.as_started(RECORD, SETTINGS, self.folder, self.design, '--recorded')
        self.assertIsNotNone(o, text[-2500:]); s = o['summary']; t = next(e[0] for e in s['events'] if e[1] == 'refused'); self.assertEqual(s['events'][-1], [t, 'refused', 'planted stop'])
        self.assertEqual(o['reason'], self.end_text(t))      # the whole hold and its end text, or a record that is too short for them by its own length; nothing else
        if at != 'largest': self.assertEqual((round(t, 3), o['reason']), (float(at), self.end_text(float(at))))      # known before this replay was started
        self.assertEqual((s['errors'], s['leg_forces'], s['left_arm_term']), ([], word, True))
        with np.load(out.replace('.json', '.npz')) as z: return t, o['reason'], s['events'], z['rows']

    def test_stop_where_the_forces_are_largest(self):
        with open(os.path.join(RECORD, 'insert_log.json')) as f: parts = [x['seg'] for x in json.load(f)['run_b']['played'] if x['t']]
        self.assertIn('leg1', parts); T = int(round(1e3 * run_b_live.STOP_RAMP_S)); print('parts of this record: %s; the arm brakes in %d ms' % (', '.join(parts), T))
        for seg in parts:
            with self.subTest(seg):
                t, why, events, on = self.stopped(seg, 'largest', 'all'); at = '%.3f' % t; t0, why0, events0, off = self.stopped(seg, at, 'off'); t1, _, _, sharp = self.stopped(seg, at, 'all', 'without')
                self.assertEqual((t, why, events, on.shape), (t0, why0, events0, off.shape)); self.assertEqual((t1, sharp.shape), (t, on.shape)); i = int(np.searchsorted(on[:, 0], t - 5e-4)); seen = float(on[-1, 0] - t); self.assertGreaterEqual(seen, min(run_b_live.HOLD_AFTER_S, self.end - t) - .0021)
                if t + run_b_live.HOLD_AFTER_S > self.end: print('%s: the record ends %.3f s after the stop, before the hold of %.1f s is over: seen %.3f s of it' % (seg, self.end - t, run_b_live.HOLD_AFTER_S, seen)); self.assertGreater(seen, .4)
                beside = [0, *range(13, 29)]; self.assertEqual(on[:, beside].tobytes(), off[:, beside].tobytes())      # time, torque and target of the arm: the forces are added to the legs only
                way = np.diff(on[i - 2:, 21:29], axis=0); speed = float(np.abs(way[0]).max()); self.assertGreater(speed, 1e-4)      # rad per tick just before the stop: the arm moves
                self.assertLess(np.abs(way[1:] - np.clip(1. - (np.arange(len(way) - 1) + .5) / T, 0., 1.)[:, None] * way[0]).max(), 1e-9); self.assertEqual(np.abs(way[1 + T:]).max(), 0.)      # and the target of the arm itself brakes evenly in T ticks, then it rests
                add, cut = on[:, 1:13] - off[:, 1:13], sharp[:, 1:13] - off[:, 1:13]; full = float(np.abs(add[i - 1]).max()); step = lambda x: float(np.abs(np.diff(x[i - 60:i + 301], axis=0)).max())
                print('%s, stop at %.3f s: forces there %.4f Nm; largest change of a leg torque per ms from 60 ms before to 300 ms after the stop [Nm]: without the forces %.4f, with them %.4f, with them but without the fade %.4f; of the forces alone %.5f and %.5f; behind the braking with minus without at most %.1e Nm' % (
                    seg, t, full, step(off[:, 1:13]), step(on[:, 1:13]), step(sharp[:, 1:13]), step(add), step(cut), np.abs(add[i + T:]).max()))
                self.assertGreater(full, .02); self.assertTrue(np.array_equal(add[:i], cut[:i])); left = np.clip(1. - (np.arange(len(add) - i) + 1.) / T, 0., 1.)[:, None] ** 2
                self.assertLess(np.abs(add[i:] - left * add[i - 1]).max(), 1e-9)      # tick by tick the forces at the stop times the square of the speed that is left
                self.assertLess(np.abs(add[i + T:]).max(), 1e-12); self.assertLess(step(add), 2.1 * full / T); self.assertLess(step(on[:, 1:13]), step(off[:, 1:13]) + .01)      # the same state as without the forces, and no step in between
                self.assertAlmostEqual(float(np.abs(cut[i] - cut[i - 1]).max()), full, delta=1e-9); self.assertGreater(step(cut), 8. * step(add))      # the control: the whole of it in one tick


if __name__ == '__main__':
    unittest.main()
