"""Checks for the milestone bench wiring (NOTES 39ae; DEVELOPMENT, default off). Run: python -m unittest trimstack.test_milestone_bench

The pure checks need no simulation or design data. The plan check needs TRIM_ROOT, TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB and the
release flags in the environment (TRIM_PLACE_SUPPORTED_RELEASE, TRIM_RELEASE_SWEPT, TRIM_RELEASE_START_DEPTH,
TRIM_SETDOWN_PRELOAD, TRIM_RETRACT_REVERSED); it is skipped otherwise."""
import json
import os
import unittest

import numpy as np

from trimstack import insert_bench as ib

FLAGS = ('TRIM_PLACE_SUPPORTED_RELEASE', 'TRIM_RELEASE_SWEPT', 'TRIM_RELEASE_START_DEPTH', 'TRIM_SETDOWN_PRELOAD',
         'TRIM_RETRACT_REVERSED')


class GripCommandWeight(unittest.TestCase):
    def test_closed_stages_full_weight(self):
        for name in ('squeeze', 'raise trim', 'align at mouth', 'insert', 'set-down'):
            self.assertEqual(ib.grip_command_weight(name, 0.), 1.)
            self.assertEqual(ib.grip_command_weight(name, 5.), 1.)

    def test_settle_and_free_stages_no_offset(self):
        for name in ('settle', 'retract', 'walk posture', 'open out'):
            self.assertEqual(ib.grip_command_weight(name, 0.), 0.)

    def test_release_ramps_linearly_to_zero(self):
        ramp = ib.GRIP_RELEASE_RAMP_S
        self.assertEqual(ib.grip_command_weight('release', 0.), 1.)
        self.assertAlmostEqual(ib.grip_command_weight('release', ramp / 2), 0.5)
        self.assertEqual(ib.grip_command_weight('release', ramp), 0.)
        self.assertEqual(ib.grip_command_weight('release', 10. * ramp), 0.)

    def test_joint_order_offset_maps_to_named_fingers(self):
        # joint order: thumb 0-2, middle 3-4, index 5-6; motor order of the last 7 actuators: thumb, index, middle
        order = np.arange(43)
        order[36:43] = [36, 37, 38, 41, 42, 39, 40]
        g = np.array([1., 2., 3., 4., 5., 6., 7.])        # joint order
        m = ib.motor_grip_offset(g, order)
        np.testing.assert_allclose(m, [1., 2., 3., 6., 7., 4., 5.])   # index (6,7) lands on motor slots of index
        with self.assertRaises(ValueError):
            ib.motor_grip_offset(g[:6], order)

    def test_offset_is_added_to_fingers_only(self):
        # the composition used in Bench.run: only the last 7 entries (fingers) move, the arm is untouched
        planned = np.arange(43, dtype=float)
        off = np.zeros(7); off[:] = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
        out = np.array(planned, float, copy=True)
        out[-7:] += ib.grip_command_weight('insert', 0.) * off
        np.testing.assert_allclose(out[:-7], planned[:-7])
        np.testing.assert_allclose(out[-7:], planned[-7:] + off)


class BaseAimEquivalence(unittest.TestCase):
    def test_range_offset_minus_6cm_is_the_dx_plus_6_aim(self):
        # the milestone plan base (band_check._base(0.06, 0, 0)) equals the executed base offset dr = -0.06 (x + 0.06)
        b_aim = ib.base_pose_offset(0., 0., dr_m=-0.06)
        expect = np.asarray(ib.DOCK_BASE, float).copy()
        expect[0] += 0.06
        np.testing.assert_allclose(b_aim[:3], expect[:3], atol=1e-9)
        np.testing.assert_allclose(np.abs(b_aim[3:]), np.abs(expect[3:]), atol=1e-9)


class MilestoneGuards(unittest.TestCase):
    @unittest.skipUnless(all(os.environ.get(k) for k in ('TRIM_ROOT', 'TRIM_HOLD_RUN', 'TRIM_CANDIDATE_LIB')),
                         'needs TRIM_ROOT, TRIM_HOLD_RUN and TRIM_CANDIDATE_LIB')
    def test_milestone_refuses_without_release_flags(self):
        if any(os.environ.get(k) == '1' for k in FLAGS):
            self.skipTest('release flags are set in this environment')
        with self.assertRaises(ValueError) as cm:
            ib.plan_variant(ib.ROOT, 'part1-83-66784-c80', 'D01', [0., 0., 0.], milestone=True, mode='insert')
        self.assertIn('TRIM_PLACE_SUPPORTED_RELEASE', str(cm.exception))


class MilestonePlan(unittest.TestCase):
    @unittest.skipUnless(all(os.environ.get(k) for k in ('TRIM_ROOT', 'TRIM_HOLD_RUN', 'TRIM_CANDIDATE_LIB')) and
                         all(os.environ.get(k) == '1' for k in FLAGS), 'needs the milestone environment (see module doc)')
    def test_milestone_plan_has_seven_segments(self):
        # the same plan as test_insert_plan.ReversedRetract, through the bench wiring
        planner, segs, rep, _grid, q_hold, _T, _slots = ib.plan_variant(
            ib.ROOT, 'part1-83-66784-c80', 'D01', [0., 0., 0.], mode='insert', milestone=True,
            plan_base=ib.base_pose_offset(0., 0., dr_m=-0.06))
        self.assertIsNone(rep.get('failure'))
        self.assertEqual(len(segs), 7)
        off = planner.milestone_grip_off
        self.assertEqual(np.shape(off), (7,))
        self.assertTrue(np.all(np.isfinite(off)))
        self.assertEqual(np.shape(q_hold), (50,))


def _imu(pitch_deg, roll_deg=0.):
    """IMU attitude (wxyz) with zero yaw, from roll and pitch (degrees)."""
    from scipy.spatial.transform import Rotation as R
    x, y, z, w = R.from_euler('ZYX', [0., pitch_deg, roll_deg], degrees=True).as_quat()
    return np.array([w, x, y, z])


class TiltGateRule(unittest.TestCase):
    """NOTES 39ae amendment: --milestone-tilt uses the tilt rule (settled attitude, |pitch| <= TILT_MAX_DEG, |roll| <= 2 deg)."""

    def _run(self, gate, pitch_fn, roll_deg=0.4, seconds=3.0, dt=0.02):
        from trimstack import transfer_place as tp
        out = ('wait', None)
        for k in range(int(seconds / dt) + 1):
            t = k * dt
            out = gate.update(t, _imu(pitch_fn(t), roll_deg))
            if out[0] != 'wait':
                return out, t
        return out, seconds

    def test_static_lean_inside_bound_is_ready(self):
        from trimstack import transfer_place as tp
        g = tp.LevelGate(0.0, tilt=True)
        (status, _), t = self._run(g, lambda t: -3.7)
        self.assertEqual(status, 'ready')
        self.assertGreaterEqual(t, tp.LEVEL_WINDOW_S * 0.9)     # settled over the window first

    def test_pitch_band_rule_refuses_the_same_lean(self):
        from trimstack import transfer_place as tp
        g = tp.LevelGate(0.0, tilt=False)
        (status, _), _ = self._run(g, lambda t: -3.7, seconds=3.0)
        self.assertEqual(status, 'wait')                          # the planner's band is -3..+1 deg

    def test_lean_beyond_bound_or_roll_is_not_ready(self):
        from trimstack import transfer_place as tp
        g = tp.LevelGate(0.0, tilt=True)
        (status, _), _ = self._run(g, lambda t: -9.0, seconds=3.0)
        self.assertEqual(status, 'wait')
        g = tp.LevelGate(0.0, tilt=True)
        (status, _), _ = self._run(g, lambda t: -3.7, roll_deg=3.0, seconds=3.0)
        self.assertEqual(status, 'wait')

    def test_unsettled_attitude_is_not_ready(self):
        from trimstack import transfer_place as tp
        g = tp.LevelGate(0.0, tilt=True)
        (status, _), _ = self._run(g, lambda t: -3.7 + 1.0 * np.sin(2 * np.pi * t), seconds=3.0)
        self.assertEqual(status, 'wait')                          # 2 deg swing > the 0.5 deg stability range

    def test_measured_base_carries_measured_pitch(self):
        from trimstack import transfer_place as tp
        from scipy.spatial.transform import Rotation as R
        base = tp.measured_base_estimate(ib.ROOT, _imu(-3.7, 0.4), np.zeros(43),
                                         0.45, 0.08, 0.0)
        q = np.asarray(base[3:7], float)
        pitch = R.from_quat([q[1], q[2], q[3], q[0]]).as_euler('ZYX', degrees=True)[1]
        self.assertAlmostEqual(pitch, -3.7, places=2)


class CommandedGripEffort(unittest.TestCase):
    """NOTES 39ae amendment 2: Bench.grip_effort against the un-offset planned posture reads about zero at the measured hold,
    while the commanded target (planned plus the grip-command offset) reads the finger PD effort (N m). Pure check."""

    class _Stub:
        pass

    def _bench(self, sensed_motor, kp):
        b, d = self._Stub(), self._Stub()
        d.qpos = np.zeros(50)
        d.qpos[7:50] = sensed_motor          # actuator order; the stub's order is the identity
        b.d = d
        b.order = np.arange(43)
        b.kp = np.full(43, float(kp))
        b.limit = np.full(43, 1e9)
        return b

    def test_offset_reference_reads_pd_effort_not_zero(self):
        kp = 10.
        hold = np.zeros(43)
        offset = np.zeros(43)
        offset[-7:] = [0.02, -0.06, -0.02, 0.03, 0.015, 0.012, 0.006]    # library closure minus measured hold (rad)
        b = self._bench(hold, kp)                             # fingers rest at the measured hold
        self.assertLess(ib.Bench.grip_effort(b, hold), 1e-12)                       # old reference: un-offset target
        # thumb group = first three finger motors (max 0.06 rad), other fingers max 0.03 rad; reading is the smaller group max
        self.assertAlmostEqual(ib.Bench.grip_effort(b, hold + offset), min(kp * 0.06, kp * 0.03), places=9)


class SlowRaiseFlag(unittest.TestCase):
    """NOTES 39ae amendment 3: --milestone-slow-raise is default off and sets the raise trim to MILESTONE_SLOW_RAISE_S."""

    def test_constant_is_the_measured_double_duration(self):
        self.assertEqual(ib.MILESTONE_SLOW_RAISE_S, 3.3)

    def test_flag_needs_milestone_and_excludes_raise_s(self):
        # the argument checks run before any model or sim is built
        with self.assertRaises(SystemExit) as c1:
            ib.main(['--milestone-slow-raise', '--out', '/nonexistent-ae3'])
        self.assertIn('needs --milestone', str(c1.exception))
        with self.assertRaises(SystemExit) as c2:
            ib.main(['--milestone', '--milestone-slow-raise', '--raise-s', '2', '--out', '/nonexistent-ae3'])
        self.assertIn('not both', str(c2.exception))


class _StubBench:
    """Planner-FK stand-in: the hand turns about z by 120 deg per unit of the first motor angle (no simulation)."""
    def wrist_fk(self, a):
        th = np.radians(120. * float(a[0]))
        R = np.array([[np.cos(th), -np.sin(th), 0.], [np.sin(th), np.cos(th), 0.], [0., 0., 1.]])
        return np.zeros(3), R


def _linear_raise(n, s_of_k):
    ang = np.zeros((n, 7))
    ang[:, 0] = s_of_k
    ang[:, 1] = 2. * np.asarray(s_of_k)
    ff = np.zeros((n, 3))
    return ang, ff


class StaticHolds(unittest.TestCase):
    """DEVELOPMENT (NOTES 39ae amendment 4): the static-hold split and the net/path rotation record (no simulation)."""
    def test_grip_offset_is_on_in_static_holds(self):
        self.assertEqual(ib.grip_command_weight('static hold 45', 0.), 1.)
        self.assertEqual(ib.grip_command_weight('static hold start', 3.), 1.)

    def test_time_law_inverse(self):
        for u in (0., .13, .5, .87, 1.):
            self.assertAlmostEqual(ib._inv_smooth(ib._smooth(u)), u, places=9)

    def test_sub_move_replays_the_planned_path(self):
        n = 21
        ang, ff = _linear_raise(n, np.linspace(0., 1., n))
        u1, u2 = .2, .6
        qa, fa = ib._sub_move(ang, ff, u1, u2, 33)
        q0, _ = ib._at_u(qa, fa, 0.)
        q1, _ = ib._at_u(qa, fa, 1.)
        np.testing.assert_allclose(q0, ib._at_u(ang, ff, u1)[0], atol=1e-12)     # endpoints are exact
        np.testing.assert_allclose(q1, ib._at_u(ang, ff, u2)[0], atol=1e-12)
        for up in (.1, .5, .9):
            got, _ = ib._at_u(qa, fa, up)
            want, _ = ib._at_u(ang, ff, u1 + (u2 - u1) * up)
            np.testing.assert_allclose(got, want, atol=1e-2)   # the bench's linear interpolation between the 33 samples (about 1 %)

    def test_net_and_path_rotation(self):
        # out and back: 0 -> 60 -> 120 -> 60 -> 0 deg: net 0 at the end, path 240, net maximum 120
        ang, _ = _linear_raise(5, [0., .5, 1., .5, 0.])
        net, path = ib.raise_path_angles(_StubBench(), ang)
        self.assertAlmostEqual(float(net[-1]), 0., places=6)
        self.assertAlmostEqual(float(net.max()), 120., places=6)
        self.assertAlmostEqual(float(path[-1]), 240., places=6)

    def test_split_structure_and_holds(self):
        n = 41
        ang, ff = _linear_raise(n, np.linspace(0., 1., n))         # net 120 deg over the raise, linear in the sample index
        segs = [('raise trim', 1.65, ang, ff), ('align at mouth', .6, np.tile(ang[-1], (4, 1)), np.zeros((4, 3)))]
        out = ib.static_hold_split(_StubBench(), segs)
        names = [s[0] for s in out]
        self.assertEqual(names[0], 'static hold start')
        self.assertEqual([x for x in names if x.startswith('static hold')],
                         ['static hold start', 'static hold 45', 'static hold 90', 'static hold align'])
        self.assertEqual(names[-1], 'align at mouth')
        moves = [s for s in out if s[0] == 'raise trim']
        self.assertAlmostEqual(sum(m[1] for m in moves), 1.65, places=9)   # the raise keeps its total time
        for s in out:
            if s[0].startswith('static hold'):
                self.assertEqual(s[1], ib.STATIC_HOLD_S)
                self.assertTrue(np.allclose(s[2], s[2][0]))                 # still: every row the same posture
        hold_net = {h['name']: h['net_deg'] for h in ib.STATIC_HOLD_PLAN}
        self.assertGreaterEqual(hold_net['static hold 45'], 45.)
        self.assertLess(hold_net['static hold 45'], 45. + 120. / (n - 1) + 1e-6)
        self.assertGreaterEqual(hold_net['static hold 90'], 90.)
        self.assertLess(hold_net['static hold 90'], 90. + 120. / (n - 1) + 1e-6)
        self.assertAlmostEqual(hold_net['static hold align'], 120., places=4)
        last_hold = [s for s in out if s[0] == 'static hold align'][0]
        np.testing.assert_allclose(last_hold[2][0], ang[-1])

    def test_no_crossing_is_refused(self):
        ang, ff = _linear_raise(11, np.linspace(0., .2, 11))         # net 24 deg only
        with self.assertRaises(ValueError):
            ib.static_hold_split(_StubBench(), [('raise trim', 1.65, ang, ff)], deg=(45.,))

    def test_flag_needs_milestone_and_gate(self):
        with self.assertRaises(SystemExit):
            ib.main(['--out', 'scratch_out', '--static-holds'])


class HoldContactBins(unittest.TestCase):
    """DEVELOPMENT (NOTES 39ae amendment 5): the thumb is binned by body name, index and middle pads stay on their pad geoms,
    and link contacts are kept out of the pad bins (no simulation; synthetic rows)."""
    def test_bin_names(self):
        self.assertEqual(ib.contact_bin('pad_index', 'hand'), 'index')
        self.assertEqual(ib.contact_bin('pad_middle', 'hand'), 'middle')
        self.assertEqual(ib.contact_bin('right_hand_thumb_2_link', 'hand'), 'thumb')
        self.assertEqual(ib.contact_bin('right_hand_index_1_link', 'hand'), 'index_link')
        self.assertEqual(ib.contact_bin('right_hand_middle_1_link', 'hand'), 'middle_link')
        self.assertEqual(ib.contact_bin('right_hand_palm_link', 'hand'), 'other')
        self.assertEqual(ib.contact_bin('right_hand_thumb_0_link', 'hand'), 'thumb_link')
        self.assertEqual(ib.contact_bin('pad_thumb', 'hand'), 'thumb')
        self.assertIsNone(ib.contact_bin('table_top', 'rack'))

    def test_summary_keeps_index_pad_separate_from_index_link(self):
        pads = [['right_hand_thumb_2_link', 'hand', 8.0, 1.0, 1.0, [0., 0., 0.], [1., 0., 0.]],
                ['right_hand_index_1_link', 'hand', 2.5, 0.5, 1.0, [0., 0., 0.], [1., 0., 0.]],
                ['pad_middle', 'hand', 6.0, 3.0, 1.0, [0., 0., 0.], [1., 0., 0.]],
                ['right_hand_palm_link', 'hand', 1.5, 0.0, 1.0, [0., 0., 0.], [1., 0., 0.]]]
        rows = [(0.5 + 0.1 * k, pads) for k in range(5)]
        out = ib.summarise_hold(rows, 1.0, 0., 0.)
        self.assertEqual(out['index']['N_min'], 0.)                 # no index pad contact: the link does not count
        self.assertEqual(out['index']['frac_ticks_N_below_0p5'], 1.)
        self.assertEqual(out['index_link']['N_mean'], 2.5)
        self.assertEqual(out['thumb']['N_mean'], 8.0)
        self.assertEqual(out['thumb']['TN_max'], 0.125)
        self.assertEqual(out['middle']['N_mean'], 6.0)
        self.assertEqual(out['other']['N_mean'], 1.5)
        self.assertEqual(out['thumb_link']['N_mean'], 0.)
        self.assertEqual(out['slip_run_ref_change_mm'], 0.)


class DiagRigidBase(unittest.TestCase):
    """DEVELOPMENT (NOTES 39ae amendment 6): the diagnostic instrument, not a result, not policy. Refusals, the score guard, the
    weld's XML, the weld pose convention (toy model under load) and the in-hand displacement fields. No simulation of the bench."""

    def tearDown(self):
        ib.DIAG_ON, ib.DIAG_LAST = False, None

    def test_guard_withholds_score_and_gate_pass(self):
        res = dict(label='x', placed=True, failed=['inside'], correct_opening=True, mouth_setback_mm=-3.0,
                   gate=dict(status='ready', pass_rule='tilt+planner'), part_rack_ticks=5)
        out = ib.diag_guard(res)
        self.assertIsNone(out['placed'])
        self.assertIsNone(out['failed'])
        self.assertIsNone(out['correct_opening'])
        self.assertIsNone(out['gate']['pass_rule'])
        self.assertEqual(out['gate']['status'], 'ready')
        self.assertFalse(out['scored'])
        self.assertEqual(out['diag_placement_measures']['placed'], True)
        self.assertEqual(out['diag_placement_measures']['gate_pass_rule'], 'tilt+planner')

        self.assertEqual(out['mouth_setback_mm'], -3.0)          # a measurement, kept
        self.assertEqual(out['part_rack_ticks'], 5)
        self.assertEqual(out['diag_label'], ib.DIAG_LABEL)

    def test_guard_withholds_nested_gate_and_pre_push_fields(self):
        res = dict(failed=['correct_opening', 'gate plan: refused', 'stand: fall'],
                   stand=dict(gate=dict(status='ready', pass_rule='tilt+planner')),
                   pre_push=dict(disp_mm=1.0, stable=True, gate=True, place_eval=dict(placed=True, inside=True)))
        out = ib.diag_guard(res)
        self.assertIsNone(out['stand']['gate']['pass_rule'])
        self.assertEqual(out['stand']['gate']['status'], 'ready')
        self.assertNotIn('place_eval', out['pre_push'])
        self.assertNotIn('gate', out['pre_push'])
        self.assertEqual(out['pre_push']['disp_mm'], 1.0)
        res2 = dict(failed=['pre-push stability', 'stand: fall'], pre_push=dict(stable=False))
        self.assertEqual(ib.diag_guard(res2)['failed_reasons'], ['stand: fall'])
        self.assertEqual(out['failed_reasons'], ['gate plan: refused', 'stand: fall'])
        self.assertNotIn('stable', out['pre_push'])
        self.assertTrue(out['diag_placement_measures']['pre_push_stable'])
        self.assertEqual(out['diag_placement_measures']['pre_push_place_eval'], dict(placed=True, inside=True))

    def test_guard_refuses_a_milestone_pass_record(self):
        with self.assertRaises(ValueError):
            ib.diag_guard(dict(milestone_pass=True))

    def test_flag_needs_milestone_and_gate(self):
        with self.assertRaises(SystemExit):
            ib.main(['--diag-rigid-base', '--out', 'unused-scratch', '--stand', 'gate'])       # no --milestone
        with self.assertRaises(SystemExit):
            ib.main(['--diag-rigid-base', '--out', 'unused-scratch', '--milestone'])           # no --stand gate
        with self.assertRaises(SystemExit):
            ib.main(['--diag-rigid-base', '--out', 'unused-scratch', '--milestone', '--stand', 'gate', '--replan'])
        self.assertFalse(ib.DIAG_ON)                             # refusals leave the instrument off

    def test_weld_xml(self):
        xml = '<mujoco><worldbody/></mujoco>'
        out = ib.with_base_weld(xml)
        self.assertIn('<weld name="diag_base_weld" body1="pelvis" active="false"', out)
        self.assertEqual(out.count('</mujoco>'), 1)
        with self.assertRaises(ValueError):
            ib.with_base_weld('<mujoco><equality/></mujoco>')    # never merged into an existing block
        with self.assertRaises(ValueError):
            ib.with_base_weld('<mujoco></mujoco></mujoco>')

    def test_weld_pose_convention_under_load(self):
        """The bench's own conversion (Bench._diag_set_pose / _diag_pose) on a toy pelvis, arm and tip under a 300 N tip load
        and a 40 N m arm torque: the pelvis must stay within 0.05 mm and 0.01 deg of the target after the engagement ramp."""
        import mujoco as mj
        from types import SimpleNamespace
        xml = ('<mujoco><option timestep="0.001" gravity="0 0 -9.81" impratio="50"/><worldbody>'
               '<body name="pelvis" pos="0 0 1"><freejoint/><geom type="box" size="0.1 0.1 0.1" mass="12"/>'
               '<body name="child" pos="0.3 0 0"><joint name="hinge" type="hinge" axis="0 1 0" damping="1"/>'
               '<geom type="capsule" fromto="0 0 0 0 0 -0.3" size="0.03" mass="4"/>'
               '<body name="tip" pos="0 0 -0.3"><geom type="sphere" size="0.05" mass="3"/></body></body></body>'
               '</worldbody><equality><weld name="diag_base_weld" body1="pelvis" active="false" solref="%s" solimp="%s"/>'
               '</equality></mujoco>' % (ib.DIAG_SOLREF, ib.DIAG_SOLIMP))
        m = mj.MjModel.from_xml_string(xml)
        d = mj.MjData(m)
        start = np.array([0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0])
        target = np.array([0.1, -0.05, 1.02, 0.99494, 0.0, 0.1005, 0.0])
        target[3:] /= np.linalg.norm(target[3:])
        stub = SimpleNamespace(m=m, d=d, diag=dict(eq=m.eq('diag_base_weld').id, p_start=start, target=target, t0=0.0))
        d.qpos[:7] = start
        mj.mj_forward(m, d)
        ib.Bench._diag_set_pose(stub, ib.Bench._diag_pose(stub, 0.))
        d.eq_active[stub.diag['eq']] = 1
        worst_p, worst_a = 0., 0.
        b, tip = m.body('child').id, m.body('tip').id
        for i in range(4000):
            u = min(1., i * 0.001 / ib.DIAG_RAMP_S)
            ib.Bench._diag_set_pose(stub, ib.Bench._diag_pose(stub, u))
            d.xfrc_applied[:] = 0
            d.xfrc_applied[tip, :3] = [300. * np.sin(i * 0.002), 150., -100.]
            d.xfrc_applied[b, 3:6] = [0., 40. * np.cos(i * 0.003), 0.]
            mj.mj_step(m, d)
            if i * 0.001 >= ib.DIAG_RAMP_S + 0.5:
                worst_p = max(worst_p, 1e3 * float(np.linalg.norm(d.qpos[:3] - target[:3])))
                worst_a = max(worst_a, ib._quat_angle_deg(d.qpos[3:7], target[3:7]))
        self.assertLess(worst_p, 0.05)
        self.assertLess(worst_a, 0.01)

    def test_hold_fields_are_in_hand_displacements(self):
        """Synthetic in-hand path over a 1.5 s hold: a 0.3 mm transient in the first 0.3 s, then 0.2 mm of creep over the
        rest of the hold. Expected: whole-hold displacement 0.5 mm; last second (0.5 to 1.5 s) creep 0.5 - 0.333 = 0.167 mm."""
        seconds = 1.5
        disp, rows = [], []
        for k in range(1501):
            t = round(k * 0.001, 4)
            x = 0.3e-3 * min(t / 0.3, 1.) + 0.2e-3 * max(0., t - 0.3) / 1.2
            disp.append((t, np.array([x, 0., 0.])))
            rows.append((t, [['pad_index', 'hand', 2.0, 0.5, 1.0, [0., 0., 0.], [1., 0., 0.]]]))
        out = ib.summarise_hold(rows, seconds, 0., 0., disp=disp, p0=np.zeros(3))
        self.assertNotIn('slip_change_mm', out)
        self.assertAlmostEqual(out['slip_run_ref_change_mm'], 0.)
        self.assertAlmostEqual(out['slip_hold_disp_mm'], 0.5, places=3)
        self.assertAlmostEqual(out['slip_last1s_creep_mm'], 0.167, places=3)
        self.assertAlmostEqual(out['slip_last1s_max_mm'], 0.167, places=3)



class NoTruthPlanLeakage(unittest.TestCase):
    """DEVELOPMENT (NOTES 39ae amend. 10, --no-truth-plan). With no_truth on, the in-hand pose that reaches the planner is the
    policy's own estimate and nothing derived from the recorded truth. Two different recorded truths must give bit-identical
    planner inputs. The planner, the scene and the hold are stubbed, so this needs no simulation and no data files."""

    @staticmethod
    def _truth(shift_mm, rot_deg):
        from scipy.spatial.transform import Rotation as Rot
        T = np.eye(4)
        T[:3, :3] = Rot.from_rotvec(np.radians([0., 0., rot_deg])).as_matrix()
        T[:3, 3] = np.array([0.30, 0.09, -0.09]) + np.asarray(shift_mm, float) * 1e-3
        return T

    def _spy_plan(self, T_truth, policy_T, no_truth, err_mm=(0., 0., 0.), milestone=False, release_flags=True):
        import types
        from unittest import mock
        from trimstack import insert_plan as _ip
        calls = []
        self_kw = []
        # DEVELOPMENT (NOTES 39ae amend. 11): the milestone branch needs the five release flags (read by plan_variant from
        # insert_plan). They are set on the module for this spy only; release_flags=False tests the refusal.
        flag_value = bool(release_flags)

        class FakePlanner:
            def __init__(self, *a, **k):
                self.arm = types.SimpleNamespace(ik_restart=False)
                self.report = {}

            def plan(self, q, T, cand, **kw):
                calls.append((np.array(q, float), np.array(T, float)))
                self_kw.append(dict(kw))
                raise ib.Unreachable('stub planner: input recorded')

            def closed_posture(self, cand):
                return np.zeros(7)

        class FakeCandidates:
            def read_text(self):
                return json.dumps({'candidates': [{'id': 'c1', 'T_part_hand': np.eye(4).tolist()}]})

        q_hold = np.zeros(50)
        with mock.patch.object(ib, 'model', lambda *a, **k: None), \
                mock.patch.object(ib, 'scene_for', lambda *a, **k: None), \
                mock.patch.object(ib, 'hold_frames', lambda m, run=None: (q_hold.copy(), T_truth.copy(), np.eye(4))), \
                mock.patch.object(ib, 'InsertPlanner', FakePlanner), \
                mock.patch.object(ib, 'CANDIDATE_LIB', FakeCandidates()), \
                mock.patch.object(ib, 'START_STATE', None), \
                mock.patch.object(ib, 'PLAN_HOLD', None), \
                mock.patch.object(ib, 'CLEAR_FINGERS_OVERRIDE', None), \
                mock.patch.object(ib, 'PLAN_BASE_OVERRIDE', None), \
                mock.patch.object(ib, 'dest_slots', lambda root: None), \
                mock.patch.object(_ip, 'SUPPORTED_RELEASE', flag_value), \
                mock.patch.object(_ip, 'RELEASE_SWEPT', flag_value), \
                mock.patch.object(_ip, 'RELEASE_START_DEPTH', flag_value), \
                mock.patch.object(_ip, 'SETDOWN_PRELOAD_ON', flag_value), \
                mock.patch.object(_ip, 'RETRACT_REVERSED', flag_value):
            if milestone and not release_flags:
                # the refusal must come from the flag check, before any planner call
                with self.assertRaisesRegex(ValueError, 'release flags'):
                    ib.plan_variant(None, 'c1', 'D01', np.asarray(err_mm, float), mode='insert', no_truth=no_truth,
                                    policy_T=policy_T, milestone=True)
                self.assertEqual(len(calls), 0)
                return None
            with self.assertRaises(ib.Unreachable):
                ib.plan_variant(None, 'c1', 'D01', np.asarray(err_mm, float), mode='insert', no_truth=no_truth,
                                policy_T=policy_T, milestone=milestone)
        self.assertEqual(len(calls), 1)
        self._last_kw = self_kw[0]
        return calls[0]

    def test_planner_input_is_the_policy_estimate_for_any_truth(self):
        policy = self._truth((3.0, -1.5, 0.5), 1.0)           # the policy's own estimate (a few mm off the truths below)
        q_a, T_a = self._spy_plan(self._truth((0., 0., 0.), 0.), policy, no_truth=True)
        q_b, T_b = self._spy_plan(self._truth((60., 40., -25.), 20.), policy, no_truth=True)
        np.testing.assert_array_equal(q_a, q_b)
        np.testing.assert_array_equal(T_a, T_b)
        np.testing.assert_array_equal(T_a, policy)

    def test_planner_input_is_not_any_recorded_truth(self):
        truth_a = self._truth((0., 0., 0.), 0.)
        truth_b = self._truth((60., 40., -25.), 20.)
        policy = self._truth((3.0, -1.5, 0.5), 1.0)
        _, T = self._spy_plan(truth_a, policy, no_truth=True)
        for truth in (truth_a, truth_b):
            self.assertFalse(np.allclose(T, truth, atol=1e-9))

    def test_flag_off_control_follows_the_recorded_truth(self):
        # control: with the flag off the planner receives the recorded truth (so the spy is not vacuous)
        truth_a = self._truth((0., 0., 0.), 0.)
        truth_b = self._truth((60., 40., -25.), 20.)
        _, T_a = self._spy_plan(truth_a, None, no_truth=False)
        _, T_b = self._spy_plan(truth_b, None, no_truth=False)
        np.testing.assert_allclose(T_a, truth_a, atol=1e-12)
        np.testing.assert_allclose(T_b, truth_b, atol=1e-12)

    def test_no_truth_refuses_missing_estimate_and_added_error(self):
        truth = self._truth((0., 0., 0.), 0.)
        with self.assertRaises(ValueError):
            self._spy_plan(truth, None, no_truth=True)
        with self.assertRaises(ValueError):
            self._spy_plan(truth, self._truth((0., 0., 0.), 0.), no_truth=True, err_mm=(1., 0., 0.))


class NoTruthMilestoneLeakage(unittest.TestCase):
    """DEVELOPMENT (NOTES 39ae amend. 11; extends amend. 10's leakage test to the milestone branch of plan_variant, which
    calls planner.plan(q_hold, T_est, ...) directly). With --milestone and --no-truth-plan, the planner input is the policy
    estimate for any recorded truth. The stubs and the spy are the parent class's (shared, not subclassed, so the parent's
    tests are not run twice)."""

    _truth = staticmethod(NoTruthPlanLeakage._truth)
    _spy_plan = NoTruthPlanLeakage._spy_plan

    def test_milestone_planner_input_is_the_policy_estimate_for_any_truth(self):
        policy = self._truth((3.0, -1.5, 0.5), 1.0)
        q_a, T_a = self._spy_plan(self._truth((0., 0., 0.), 0.), policy, no_truth=True, milestone=True)
        # the call must be the milestone branch's own planner.plan (closed_from_hold and hold_fingers are set only there)
        self.assertTrue(self._last_kw.get('closed_from_hold') is True)
        self.assertIn('hold_fingers', self._last_kw)
        q_b, T_b = self._spy_plan(self._truth((60., 40., -25.), 20.), policy, no_truth=True, milestone=True)
        np.testing.assert_array_equal(q_a, q_b)
        np.testing.assert_array_equal(T_a, T_b)
        np.testing.assert_array_equal(T_a, policy)

    def test_milestone_flag_off_control_follows_the_recorded_truth(self):
        truth_a = self._truth((0., 0., 0.), 0.)
        truth_b = self._truth((60., 40., -25.), 20.)
        _, T_a = self._spy_plan(truth_a, None, no_truth=False, milestone=True)
        self.assertTrue(self._last_kw.get('closed_from_hold') is True)
        _, T_b = self._spy_plan(truth_b, None, no_truth=False, milestone=True)
        np.testing.assert_allclose(T_a, truth_a, atol=1e-12)
        np.testing.assert_allclose(T_b, truth_b, atol=1e-12)

    def test_milestone_no_truth_refuses_a_missing_estimate_and_added_error(self):
        truth = self._truth((0., 0., 0.), 0.)
        with self.assertRaisesRegex(ValueError, 'no_truth'):
            self._spy_plan(truth, None, no_truth=True, milestone=True)
        with self.assertRaisesRegex(ValueError, 'no_truth'):
            self._spy_plan(truth, self._truth((0., 0., 0.), 0.), no_truth=True, milestone=True, err_mm=(1., 0., 0.))

    def test_milestone_refuses_without_the_release_flags(self):
        policy = self._truth((3.0, -1.5, 0.5), 1.0)
        self._spy_plan(self._truth((0., 0., 0.), 0.), policy, no_truth=True, milestone=True, release_flags=False)


class ReferenceModeRecord(unittest.TestCase):
    """NOTES 39bi: the result record states the SONIC reference mode. Default 'stand' is the unchanged behaviour."""

    def test_stand_is_the_default_mode_and_not_live(self):
        rec = ib.reference_mode_record('stand')
        self.assertEqual(rec, dict(sonic_ref_mode='stand', sonic_ref_live=False))

    def test_live_mode_is_recorded(self):
        rec = ib.reference_mode_record('live')
        self.assertEqual(rec, dict(sonic_ref_mode='live', sonic_ref_live=True))

    def test_unknown_mode_is_refused(self):
        for bad in ('home', 'hold', '', None):
            with self.assertRaises(ValueError):
                ib.reference_mode_record(bad)

    def test_parser_default_is_stand(self):
        # the argument default must match the unchanged behaviour: a run without --sonic-ref is recorded as stand
        import inspect
        src = inspect.getsource(ib.main)
        self.assertIn("'--sonic-ref', choices=['stand', 'live'], default='stand'", src)


if __name__ == '__main__':
    unittest.main()
