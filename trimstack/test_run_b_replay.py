"""Offline replay of run B: timing table, arguments, and that no live module uses it. The replay itself needs a recorded run and is not run here."""
import tempfile
import contextlib
import io
import mmap
import os
import re
import time
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from . import policy, wrist_fit
from . import run_b_live
from . import run_b_replay as RR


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
        with contextlib.redirect_stderr(io.StringIO()) as err, mock.patch.object(RR, 'replay', side_effect=AssertionError('started')):
            for args, text in ((base[:-2], '--stop-picture-after'), (base[:-4] + base[-2:], '--picture-after'), (base[:8] + base[10:], '--later-W'), (base, 'exists')):
                with self.assertRaises(SystemExit):
                    RR.main(args)
                self.assertIn(text, err.getvalue().splitlines()[-1])

    def test_exit_code(self):
        base = ['run', '/nowhere/out.json', '--template', __file__, '--stage1', __file__, '--entry', __file__, '--later-W', 'd', '--odometry', '0', '0', '--picture-after', '1', '--stop-picture-after', '.5']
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

    def test_no_live_module_uses_the_replay(self):
        """The recorded part pose of an earlier walk is allowed in the offline replay only."""
        here = Path(RR.__file__).resolve().parent
        self.assertEqual([p.name for p in here.glob('*.py') if p.name not in ('run_b_replay.py', 'test_run_b_replay.py', 'test_wrist_fit.py') and re.search('run_b_replay|later_W|W_stage2', p.read_text())], [])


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


if __name__ == '__main__':
    unittest.main()
