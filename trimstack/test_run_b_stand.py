"""What the robot itself says about its stand at the rest record (run_b_parts.RestStand in rest_feet.GateFeeder): standstill and height from the legs. The fit is a stand-in that always agrees; the model is the real one.
Needs TRIM_ROOT; the record needs TRIM_RUN_B_RECORD. Run: python -B -m trimstack.test_run_b_stand"""
import json
import os
import unittest
from pathlib import Path
from unittest import mock

import numpy as np
from scipy.spatial.transform import Rotation as R

from . import motion, rest_feet as RF, run_b_flow as RBF, run_b_live as RL, run_b_parts as RP

ROOT, GATE, FRAME, FULL = os.environ.get('TRIM_ROOT'), 10.0, np.ones((270, 480), np.float32), np.ones((540, 960), np.float32)


def wxyz(rx=0., ry=0., rz=0.):
    return R.from_euler('xyz', [rx, ry, rz], degrees=True).as_quat(scalar_first=True)


@unittest.skipUnless(ROOT, 'needs TRIM_ROOT')
class Case(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = motion._Arm(Path(ROOT)).m; cls.j = np.zeros(43)
        for s in ('left', 'right'):                                # bent knees, soles parallel to the floor
            for n, v in (('hip_pitch', -.3), ('knee', .6), ('ankle_pitch', -.3)): cls.j[cls.at('%s_%s_joint' % (s, n))] = v

    @classmethod
    def at(cls, name):
        return int(cls.m.joint(name).qposadr[0]) - 7

    def feed(self, stand, gyro=lambda t: 0., joints=None, old=0., last=6.):
        """Ticks from the gate on; gyro(t): turning in deg/s; a picture every 0.1 s, delivered `old` s after it was taken. Returns (tick of the record or None, answer, feeder)."""
        with mock.patch.object(RF, 'DEST_FIT_IMU_YAW', True), mock.patch.object(RF, 'transit_rest_fit', lambda *a, **k: (.4886, 0., -.0274)):
            f = RF.GateFeeder(wxyz(), GATE, .4886, (-.4886, -.0274), 'root', **({} if stand is None else dict(stand=stand)))
            for k in range(1, int(last * 1000)):
                t = round(GATE + k * 1e-3, 6); j = self.j if joints is None else joints(t); n = k - int(round(old * 1000)); new = n > 0 and n % 100 == 0
                out = f.tick(t, np.r_[j, np.zeros(43), 0., 0., np.radians(gyro(t)), 0., 0., 9.81, 0., 0.], FRAME if new else None, round(GATE + n * 1e-3, 6) if new else None)
                if out is not None: return t, out, f
        return None, None, f


class Still(Case):
    def stand(self):
        return RP.RestStand(self.m, False, RL.REST_STILL_WAIT_S)

    def test_without_the_rule_a_turning_robot_gets_a_record(self):
        """The hole that the rule closes: five fits agree, although the robot turns with 6.5 deg/s."""
        t, out, _ = self.feed(None, gyro=lambda t: 6.5); self.assertIsInstance(out, dict); self.assertAlmostEqual(t, GATE + 1.4)

    def test_a_turning_robot_gets_no_record(self):
        s = self.stand(); t, out, f = self.feed(s, gyro=lambda t: 6.5); self.assertEqual(out, 'not measured'); self.assertAlmostEqual(t, GATE + 5.001, places=6); self.assertGreater(f.dropped['moving'], 40)
        self.assertIn('no accepted fit within 5.0 s', f.reason); self.assertIn('not at rest: wrist against the feet 0.00 / 0.00 mm/s, mean gyro 6.500 deg/s', s.why)
        arm = self.at('right_elbow_joint')                                   # the gyro is quiet, the arm moves
        s = self.stand(); _, out, _ = self.feed(s, joints=lambda t: self.j + np.eye(43)[arm] * .01 * (t - GATE)); self.assertEqual(out, 'not measured'); self.assertRegex(s.why, 'not at rest: wrist against the feet [1-9]')

    def test_a_standing_robot_gets_the_same_record_at_the_same_tick(self):
        a, b = self.feed(None), self.feed(self.stand()); self.assertEqual(a[0], b[0]); self.assertEqual({k: b[1][k] for k in a[1]}, a[1])
        self.assertAlmostEqual(b[1]['still_first'], GATE + RP.REST_WINDOW_S, places=6); self.assertEqual(b[1]['still_first'], b[1]['still_since'])

    def test_all_pictures_after_the_rule_has_passed(self):
        """Turning until 2.25 s: the window of 0.3 s is quiet 2.55 s after the gate, the fifth picture after that is the record."""
        t, out, _ = self.feed(self.stand(), gyro=lambda t: 6.5 if t < GATE + 2.25 else 0.); self.assertIsInstance(out, dict); self.assertTrue(2.5 < out['still_since'] - GATE < 2.56, out); self.assertAlmostEqual(t, GATE + 3.0)

    def test_a_movement_in_between_starts_the_pictures_again(self):
        """Quiet, a turn from 1.25 to 1.35 s (three pictures are fitted already), quiet: five new pictures."""
        t, out, _ = self.feed(self.stand(), gyro=lambda t: 6.5 if 1.25 < t - GATE < 1.35 else 0.); self.assertGreater(out['still_since'], out['still_first']); self.assertTrue(1.6 < out['still_since'] - GATE < 1.66, out); self.assertAlmostEqual(t, GATE + 2.1)

    def test_old_picture(self):
        """A picture of 0.15 s ago counts by the time at which it was TAKEN, and only while the robot still stands."""
        t, out, f = self.feed(self.stand(), gyro=lambda t: 6.5, old=.15); self.assertEqual((out, f.dropped['stale']), ('not measured', 0))
        t, out, f = self.feed(self.stand(), gyro=lambda t: 6.5 if t < GATE + 2.25 else 0., old=.15); self.assertAlmostEqual(t, GATE + 3.15)      # taken at 2.6 to 3.0 s, not the one of 2.5 s that came at 2.65 s
        self.assertGreater(f.dropped['moving'], 0)

    def test_limits_of_the_time(self):
        self.assertEqual(RL.rest_rules({}), dict(height='fixed', still=False, wait_s=4.)); self.assertEqual(RL.rest_rules({RL.REST_STILL: '1', RL.REST_HEIGHT: 'legs'}), dict(height='legs', still=True, wait_s=5.))
        for env, text in (({RL.REST_STILL: 'yes'}, 'must be 0 or 1'), ({RL.REST_HEIGHT: 'measured'}, 'must be fixed or legs'), ({RL.REST_HEIGHT: 'legs', RL.REST_STILL: '1', 'TRIM_PLACE_MEASURED_BASE': '1'}, 'only one may be on'), ({RL.REST_HEIGHT: 'legs'}, 'needs TRIM_RUN_B_REST_STILL=1'), ({RL.REST_HEIGHT: 'legs', RL.REST_STILL: '0'}, 'needs TRIM_RUN_B_REST_STILL=1')):
            with self.assertRaisesRegex(ValueError, text): RL.rest_rules(env)
        self.assertEqual(RL.rest_rules({'TRIM_PLACE_MEASURED_BASE': '1'})['height'], 'fixed')
        self.assertEqual([RL.rest_ticks(RL.rest_rules(x)) for x in ({}, {RL.REST_STILL: '1'})], [4000, 5102])      # with the rule longer than the measurement: that one ends first and names the reason
        for ticks, late in ((None, 4.0), (5102, 5.102)):
            f = RBF.RunBFlow(None, None, drift=dict(a_mm=2., b_mm_s=2., body_mm=((1., 1., 1.),) * 2, lag_mm=(1., 1., 1.)), rest_ticks=ticks); f.takeover(GATE)
            self.assertFalse(f.rest(GATE, GATE + late - .001, None)); self.assertEqual(f.state, 'rest'); f.rest(GATE, GATE + late, None); self.assertEqual(f.state, 'refused'); self.assertIn('%d ticks' % (late * 1000), f.reason)


class Height(Case):
    def record(self, joints=None):
        """joints(t) or None for the standing robot. Returns (tick, answer, feeder, stand)."""
        s = RP.RestStand(self.m, True, RL.REST_STILL_WAIT_S); return self.feed(s, joints=joints) + (s,)

    def lowest(self, j, quat):
        """Without SoleHeight: pelvis over the lowest points of both feet (mj_forward of the whole model), mean of the feet."""
        d = RP.mj.MjData(self.m); d.qpos[:] = 0.; d.qpos[3:7] = quat; d.qpos[7:50] = j; RP.mj.mj_forward(self.m, d)
        return -np.mean([min(d.geom_xpos[g][2] - self.m.geom_size[g, 0] for g in range(self.m.ngeom) if self.m.geom_bodyid[g] == self.m.body(s + '_ankle_roll_link').id and self.m.geom_type[g] == 2) for s in ('left', 'right')])

    def bent(self, deg, side='left', name='ankle_pitch'):
        j = self.j.copy(); j[self.at('%s_%s_joint' % (side, name))] += np.radians(deg); return j

    def test_height_of_the_model(self):
        t, out, _, _ = self.record(); self.assertAlmostEqual(out['z'], self.lowest(self.j, wxyz()), places=6); self.assertEqual((out['z_fixed'], out['z_source'], out['heights_refused']), (RF.PLACE_BASE_Z, 'legs', 0)); a, b = out['soles']['mean_of_s']; self.assertAlmostEqual(b, t); self.assertAlmostEqual(a, t - .299); self.assertGreaterEqual(a, out['still_since']); self.assertNotAlmostEqual(out['z'], out['z_fixed'], places=3)
        a, b = self.feed(None), self.feed(RP.RestStand(self.m, True, 5.)); self.assertEqual(a[0], b[0]); self.assertEqual({k: b[1][k] for k in a[1] if k != 'z'}, {k: a[1][k] for k in a[1] if k != 'z'})      # only z is another one
        c = self.feed(RP.RestStand(self.m, False, 5.))[1]; self.assertEqual((c['z'], c['z_source']), (RF.PLACE_BASE_Z, 'fixed'))
        deeper = self.j.copy()
        for s in ('left', 'right'):
            for n, v in (('hip_pitch', -.05), ('knee', .1), ('ankle_pitch', -.05)): deeper[self.at('%s_%s_joint' % (s, n))] += v
        z = self.record(lambda t: deeper)[1]['z']; self.assertAlmostEqual(z, self.lowest(deeper, wxyz()), places=6); self.assertLess(z, out['z'] - .005)

    def test_along_gravity_and_without_heading(self):
        h = RP.SoleHeight(self.m); lean = self.j.copy()
        for s in ('left', 'right'): lean[self.at('%s_ankle_pitch_joint' % s)] -= np.radians(2.)
        for _ in range(h.n): h.add(lean)
        for yaw in (0., 41.):
            r = h.measure(R.from_matrix(R.from_euler('z', yaw, degrees=True).as_matrix() @ R.from_euler('y', 2., degrees=True).as_matrix()).as_quat(scalar_first=True)); self.assertTrue(r['ok'], r); self.assertLess(max(r['tilt_deg']), 1e-4); self.assertAlmostEqual(r['height_m'], self.lowest(lean, wxyz(ry=2.)), places=6)
        self.assertFalse(h.measure(wxyz())['ok'])                            # the same angles without the attitude: soles tilted by 2 deg

    def test_limits_of_the_soles(self):
        for name in ('ankle_pitch', 'ankle_roll'):
            for f, ok in ((.97, True), (1.03, False)):
                t, out, _, s = self.record(lambda t, j=self.bent(f * RP.SOLE_TILT_DEG, name=name): j); self.assertEqual(isinstance(out, dict), ok, (name, f, s.heights))
        def shorter(mm):                                                                                                                       # left leg bent more, its sole stays flat
            j = self.j.copy(); a = np.radians(mm / 2.); j[self.at('left_hip_pitch_joint')] -= a; j[self.at('left_knee_joint')] += 2 * a; j[self.at('left_ankle_pitch_joint')] -= a; return j
        unit = self.record(lambda t: shorter(.1))[3].heights[-1]['level_mm'] / .1
        for f, ok in ((.95, True), (1.05, False)):
            _, out, _, s = self.record(lambda t, j=shorter(f * RP.SOLE_LEVEL_MM / abs(unit)): j); x = s.heights[-1]; self.assertEqual(isinstance(out, dict), ok, x); self.assertLess(max(x['tilt_deg']), .01); self.assertAlmostEqual(abs(x['level_mm']), f * RP.SOLE_LEVEL_MM, delta=.02)

    def test_refused_twice_is_the_end(self):
        """No third try and no way back to the fixed height; the end comes before the time limit and names what was measured."""
        t, out, f, s = self.record(lambda t, j=self.bent(1.): j); self.assertEqual((out, s.refused, len(s.heights)), ('not measured', 2, 2)); self.assertIsNone(f.gate._result)
        for text in (s.why, f.reason): self.assertRegex(text, 'height from the legs refused 2 x: the soles are not flat and equally high: tilt 1.00 / 0.00 deg .limit 0.6.')
        self.assertAlmostEqual(t, GATE + 2.1)                                 # first try at 1.4 s; 300 ticks of standstill anew until 1.7 s; five pictures from 1.7 s on
        self.assertEqual(f.tick(t + .001, np.r_[self.j, np.zeros(46), 0., 0., 9.81, 0., 0.]), 'not measured')

    def test_refused_once_then_good(self):
        """The left sole comes down between the two tries. The second height is measured after the robot has shown standstill anew, from new pictures and new joints only."""
        t, out, _, s = self.record(lambda t: self.bent(1.) if t < GATE + 1.45 else self.j); self.assertIsInstance(out, dict); self.assertEqual((s.refused, out['heights_refused'], [x['ok'] for x in s.heights], out['z_source']), (1, 1, [False, True], 'legs'))
        self.assertAlmostEqual(out['z'], self.lowest(self.j, wxyz()), places=6); self.assertGreater(out['still_since'], GATE + 1.45); self.assertGreaterEqual(t, out['still_since'] + .4)

    def test_the_time_limit_holds_for_both_tries_together(self):
        t, out, f, s = self.record(lambda t: self.bent(1.) if t < GATE + 1.45 else self.j + np.eye(43)[self.at('right_elbow_joint')] * .01 * (t - GATE)); self.assertEqual((out, s.refused), ('not measured', 1)); self.assertAlmostEqual(t, GATE + 5.001, places=6)
        self.assertIn('refused 1 x', s.why); self.assertIn('not at rest', s.why); self.assertIn('no accepted fit within 5.0 s', f.reason)

    def test_only_ticks_of_the_standing_robot(self):
        """The robot stands, bends its left knee from 0.6 s to 1.2 s and stands again. At every tick the mean holds only joints from the present standstill on."""
        knee = np.eye(43)[self.at('left_knee_joint')]; st = RP.RestStand(self.m, True, 5.); s = st.soles; seen = []
        for k in range(1, 2000):
            st.step(GATE + k * 1e-3, self.j + knee * np.clip(k * 1e-3 - .6, 0., .6), np.zeros(3)); seen.append(st.since)
            self.assertEqual(len(s.rows), 0 if st.since is None else min(s.n, round((GATE + k * 1e-3 - st.since) * 1e3) + 1), k)
        self.assertEqual((st.first, len({x for x in seen if x is not None})), (seen[299], 2)); self.assertGreater(st.since, GATE + 1.2); self.assertTrue(all(np.array_equal(x, self.j + knee * .6) for x in s.rows))

    def test_a_model_without_the_spheres_is_refused(self):
        with mock.patch.object(RP, 'mj', mock.Mock(wraps=RP.mj, mjtGeom=mock.Mock(mjGEOM_SPHERE=99))):
            with self.assertRaisesRegex(ValueError, '0 contact spheres at the left foot, 4 expected'): RP.SoleHeight(self.m)


class LowestA(unittest.TestCase):
    def test_by_the_source_of_the_height(self):
        for source, low, good in (('legs', 1.4, 1.5), ('fixed', 2.4, 2.5)): self.assertIn('at least %.1f mm with the ' % good, RL.lowest_a(low, source)); self.assertEqual(RL.lowest_a(good, source), '')

    def test_at_the_rest_record_of_the_run(self):
        """The driver with stand-ins: the field of the record decides, not the setting; a replay (check_a off) goes on. A record from another source than the setting names is an error."""
        from . import test_run_b_live as TL

        class Rest(TL.StubRest):
            source = None
            def record(self): return dict(TL.StubRest.record(self), **({} if self.source is None else dict(z_source=self.source)))
        legs, fixed = dict(height='legs', still=True, wait_s=5.), dict(height='fixed', still=False, wait_s=4.); case = TL.Case()
        for source, rules, a, check, refused in ((None, fixed, 2.4, True, 'at least 2.5 mm with the fixed pelvis height'), (None, fixed, 2.5, True, ''), (None, fixed, 2.0, False, ''), ('legs', legs, 1.4, True, 'at least 1.5 mm with the pelvis height from the legs'), ('legs', legs, 1.5, True, ''),
                                                 (None, legs, 1.5, True, 'rest record: pelvis height fixed, setting legs'), ('fixed', legs, 2.5, True, 'rest record: pelvis height fixed, setting legs'), ('legs', fixed, 2.5, True, 'rest record: pelvis height legs, setting fixed')):
            with self.subTest(source=source, rules=rules['height'], a=a, check=check), case.short():
                rest = Rest(); rest.source = source; case_drift = mock.patch.dict(TL.WAITS, drift=dict(TL.WAITS['drift'], a_mm=a))
                with case_drift: r = TL.Rig(rest=rest); r.live.p.update(rest_rules=rules, check_a=check); r.run(); s = r.live.summary()
                if refused: self.assertEqual(r.states, ['rest', 'refused'], r.c.reason); self.assertIn(refused, r.c.reason); case.always(r); self.assertEqual(s['end_kind'], 'error' if 'setting' in refused else 'rule'); self.assertNotIn('nominal plan', [j['name'] for j in s['jobs']])
                else: self.assertEqual(r.states, TL.DOWN, r.c.reason); self.assertEqual(s['rest_stand']['z_source'], source or 'fixed')


class LogOfTheConditions(Case):
    """The four fields of the log that the registration names (run_b_live.start_conditions), each with a planted opposite."""
    NAMES = ['height_from_the_legs', 'record_after_standstill', 'a_for_this_height', 'refused_height']

    def run_rest(self, height=True, stand=True, joints=None, gyro=0.):
        """The real hook with the real feeder, only the fit is a stand-in. Returns (hook, lines of the log)."""
        from types import SimpleNamespace
        from . import run_b_rest
        lines = []; cont = SimpleNamespace(log=lines.append, t0=GATE - .5, hold_s=90., wrist_req_done=True); hook = run_b_rest.make_rest_hook(cont, 'root', plan_follows=True, stand=RP.RestStand(self.m, height, RL.REST_STILL_WAIT_S) if stand else None)
        with mock.patch.object(RF, 'DEST_FIT_IMU_YAW', True), mock.patch.object(RF, 'transit_rest_fit', lambda *a, **k: (.4886, 0., -.0274)):
            for k in range(6000):
                t = round(GATE + k * 1e-3, 6); new = k > 0 and k % 100 == 0
                hook(t, self.j if joints is None else joints(t), False, 'rest', dict(imu=wxyz(), odometry_xy=(-.4886, -.0274), rates=np.zeros(43), gyro=np.radians([gyro, 0., 0.]), accel=np.array([0., 0., 9.81]), depth=FULL if new else None, depth_t=t if new else None))
                if hook.state() not in ('waiting_gate', 'feeding'): break
        return hook, lines

    def fields(self, a=1.5, **kw):
        hook, _ = self.run_rest(**kw); c = RL.start_conditions(hook.record(), hook.stand(), a); self.assertEqual(list(c), self.NAMES); self.assertEqual(json.loads(json.dumps(c)), c); return c, {k: x['ok'] for k, x in c.items()}

    def flat_from(self, at):
        bent = self.j.copy(); bent[self.at('left_ankle_pitch_joint')] += np.radians(1.); return lambda t: bent if t < GATE + at else self.j

    def test_good_record(self):
        c, ok = self.fields(); self.assertEqual(ok, dict.fromkeys(self.NAMES, True)); b = c['record_after_standstill']; self.assertAlmostEqual(b['standstill_first_s'], GATE + .301, delta=.002); self.assertGreaterEqual(b['mean_of_s'][0], b['standstill_first_s']); self.assertAlmostEqual(b['mean_of_s'][1], b['record_s'])
        self.assertEqual((c['height_from_the_legs']['source'], c['a_for_this_height']['a_mm'], c['a_for_this_height']['lowest_mm'], c['refused_height']['refused'], [x['ok'] for x in c['refused_height']['heights']]), ('legs', 1.5, 1.5, 0, [True]))
        self.assertEqual({k: v for k, v in self.fields(a=1.4)[1].items() if not v}, dict(a_for_this_height=False))

    def test_refused_once(self):
        c, ok = self.fields(joints=self.flat_from(1.45)); self.assertTrue(all(ok.values()), c); x = c['refused_height']; self.assertEqual((x['refused'], [h['ok'] for h in x['heights']]), (1, [False, True])); self.assertAlmostEqual(x['heights'][0]['tilt_deg'][0], 1., places=2)
        self.assertGreater(c['record_after_standstill']['mean_of_s'][0], x['heights'][0]['at_s'] + .29)

    def test_refused_twice(self):
        hook, lines = self.run_rest(joints=self.flat_from(9.)); self.assertEqual((hook.state(), hook.record()), ('not_measured', None)); self.assertRegex(' '.join(lines), 'rest pose not measured at .*height from the legs refused 2 x'); self.assertIn('refused 2 x', hook.why())
        c, ok = self.fields(joints=self.flat_from(9.)); self.assertEqual(ok, dict(height_from_the_legs=False, record_after_standstill=False, a_for_this_height=False, refused_height=True)); self.assertEqual((c['refused_height']['refused'], len(c['refused_height']['heights']), c['height_from_the_legs']['source']), (2, 2, None))

    def test_other_ends_and_settings(self):
        c, ok = self.fields(gyro=6.5); self.assertEqual((ok['height_from_the_legs'], c['refused_height']['heights'], c['record_after_standstill']['standstill_first_s']), (False, [], None))
        for kw, a, source_ok in ((dict(height=False), 2.4, False), (dict(height=False), 2.5, True), (dict(stand=False), 2.5, None)):
            c, ok = self.fields(a=a, **kw); self.assertEqual((ok['height_from_the_legs'], ok['record_after_standstill'], ok['refused_height']), (False,) * 3)
            if source_ok is not None: self.assertEqual((ok['a_for_this_height'], c['a_for_this_height']['lowest_mm'], c['height_from_the_legs']['source']), (source_ok, 2.5, 'fixed'))

    def test_planted_records(self):
        """Records that the program must never make: each is NOT MET in its own field only."""
        hook, _ = self.run_rest(); rec, stand = hook.record(), hook.stand(); a, b = rec['soles']['mean_of_s']; first = stand['first_s']; bad, good = dict(ok=False, at_s=1.), dict(ok=True, at_s=2.)
        for name, r, s in (('record_after_standstill', dict(rec, soles=dict(rec['soles'], mean_of_s=[first - .001, b])), stand), ('record_after_standstill', dict(rec, t=first - .001), stand), ('record_after_standstill', rec, dict(stand, first_s=None)), ('record_after_standstill', dict(rec, still_since=a + .001), stand), ('record_after_standstill', dict(rec, still_since=None), stand), ('height_from_the_legs', dict(rec, z_source='fixed'), stand),
                           ('refused_height', rec, dict(stand, heights=[bad, bad, good])), ('refused_height', rec, dict(stand, heights=[bad])), ('refused_height', rec, dict(stand, heights=[])), ('refused_height', None, dict(stand, heights=[bad, good]))):
            with self.subTest(name, heights=s['heights']):
                c = RL.start_conditions(r, s, 2.5)
                if r is None: self.assertFalse(c[name]['ok'])
                else: self.assertEqual([k for k, x in c.items() if not x['ok']], [name])

    def test_the_time_limit_in_the_driver_names_the_reason(self):
        """Driver, real hook and real feeder; the fit and the sensor rows are made up. Never still; one refused height and then never still; the fifth picture exactly at the limit, whose record is used; and the standing robot as the control."""
        from . import run_b_rest, test_run_b_live as TL
        case, me, rules = TL.Case(), self, RL.rest_rules({RL.REST_STILL: '1', RL.REST_HEIGHT: 'legs'}); bent = self.j.copy(); bent[self.at('left_ankle_pitch_joint')] += np.radians(1.)

        class Rest:
            """A picture every 0.1 s. joints(s), gyro(s) in deg/s: s seconds after the gate."""
            def __init__(self, gyro=lambda s: 0., joints=lambda s: me.j): self.gyro, self.joints, self.hook = gyro, joints, None
            def __call__(self, t, joints, leg_done, state, feed):
                if self.hook is None: self.hook = run_b_rest.make_rest_hook(self.cont, 'root', plan_follows=True, stand=RP.RestStand(me.m, True, rules['wait_s'])); self.state, self.record, self.gate_t, self.why, self.stand = (getattr(self.hook, k) for k in ('state', 'record', 'gate_t', 'why', 'stand'))
                g = self.gate_t(); s = 0. if g is None else t - g; n = int(round(s * 1000)); new = n > 0 and n % 100 == 0
                self.hook(t, self.joints(s), leg_done, state, dict(imu=wxyz(), odometry_xy=(-.4886, -.0274), rates=np.zeros(43), gyro=np.radians([self.gyro(s), 0., 0.]), accel=np.array([0., 0., 9.81]), depth=FULL if new else None, depth_t=t if new else None))
            def state(self): return 'waiting_gate'
            def gate_t(self): return None
        for name, rest, want in (('never still', Rest(gyro=lambda s: 6.5), r'^rest pose: not_measured; not at rest: wrist against the feet .* mean gyro 6\.500 deg/s'),
                                 ('one refused height, then never still', Rest(joints=lambda s: bent, gyro=lambda s: 6.5 if s > 1.5 else 0.), r'^rest pose: not_measured; height from the legs refused 1 x: the soles .*; not at rest: .* mean gyro 6\.500'),
                                 ('fifth picture at the limit', Rest(joints=lambda s: self.j + np.eye(43)[self.at('right_elbow_joint')] * .02 * min(s, 4.35)), 5.), ('standing', Rest(), 1.4)):
            with self.subTest(name), case.short(REST_SLOT_S=.1), mock.patch.dict(TL.WAITS, drift=dict(TL.WAITS['drift'], a_mm=1.5)), mock.patch.object(RF, 'DEST_FIT_IMU_YAW', True), mock.patch.object(RF, 'transit_rest_fit', lambda *a, **k: (.4886, 0., -.0274)):
                r = TL.Rig(rest=rest); r.live.p.update(rest_rules=rules, check_a=True); r.live.conn.flow.rest_ticks = RL.rest_ticks(rules); r.run(); case.always(r); x = r.live.summary(); c = x['start_conditions']
                if isinstance(want, str):
                    self.assertEqual(r.states, ['rest', 'refused']); self.assertRegex(x['reason'], want); self.assertEqual(x['end_kind'], 'rule'); self.assertAlmostEqual(x['events'][-1][0] - rest.gate_t(), 5.001, places=6); self.assertEqual(len(c['refused_height']['heights']), int('refused 1 x' in want))
                else: self.assertEqual(r.states, TL.DOWN, x['reason']); self.assertAlmostEqual(x['rest_record']['t'] - rest.gate_t(), want, places=6); self.assertTrue(all(y['ok'] for y in c.values()), c)

    def test_in_the_log_of_the_driver(self):
        """The driver writes the fields for a run that goes to its end and for one that ends at the second refused height, with the legs held."""
        from . import test_run_b_live as TL
        case = TL.Case(); good, twice = self.run_rest()[0], self.run_rest(joints=self.flat_from(9.))[0]
        for hook, final in ((good, 'accepted'), (twice, 'not_measured')):
            class Rest(TL.StubRest):
                def record(self): return dict(TL.StubRest.record(self), **{k: hook.record()[k] for k in ('z_source', 'soles')})
                def stand(self): return hook.stand()
                def why(self): return hook.why()
            with self.subTest(final), case.short(), mock.patch.dict(TL.WAITS, drift=dict(TL.WAITS['drift'], a_mm=1.5)):
                r = TL.Rig(rest=Rest(final=final)); r.live.p.update(rest_rules=dict(height='legs', still=True, wait_s=5.), check_a=True); r.run(); c = r.live.summary()['start_conditions']; self.assertEqual(list(c), self.NAMES); case.always(r)
                if hook is good: self.assertEqual(r.states, TL.DOWN); self.assertEqual((c['height_from_the_legs']['ok'], c['a_for_this_height'], c['refused_height']['ok']), (True, dict(ok=True, a_mm=1.5, lowest_mm=1.5), True))
                else: self.assertEqual(r.states, ['rest', 'refused']); self.assertRegex(r.c.reason, 'rest pose: not_measured; height from the legs refused 2 x: the soles'); self.assertEqual(r.live.summary()['end_kind'], 'rule'); self.assertEqual((c['refused_height']['refused'], c['refused_height']['ok']), (2, True))


if __name__ == '__main__':
    unittest.main()
