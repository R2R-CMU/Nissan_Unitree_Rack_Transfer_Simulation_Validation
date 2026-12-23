"""slot_plan: a synthetic case without robot model and data (always runs), and the recorded walk 25 example (planning data of 2026-12-23,
simulator stand-ins for the measured values) with planted wrong inputs. The planner itself never sees a simulator state.
The example needs TRIM_ROOT (design files: approach.xml, scene.json, g1_free.xml) and SLOT_PLAN_EXAMPLE (the npz file, not in the
repository); what is missing is named in the skip message. Run: python -B -m trimstack.test_slot_plan"""
import os
import re
import unittest

import mujoco
import numpy as np

from . import arm_fk
from . import slot_plan as SP

ROOT = os.environ.get('TRIM_ROOT', '')
GRASP = ('right_hand_thumb_2_link', 'right_hand_middle_1_link', 'right_hand_index_1_link')      # contacts of the S15 grip of the example
EXAMPLE = os.environ.get('SLOT_PLAN_EXAMPLE', '')
MISSING = [n for n, ok in (('TRIM_ROOT (design files)', os.path.isfile(os.path.join(ROOT, 'approach.xml'))), ('SLOT_PLAN_EXAMPLE (walk 25 example, npz)', os.path.isfile(EXAMPLE))) if not ok]
EX = {} if MISSING else dict(np.load(EXAMPLE))
post = lambda k: dict(zip([str(n) for n in EX['posture_names']], [float(v) for v in EX[k]]))


class Synthetic(unittest.TestCase):
    """No model, no recorded data: a plank of 400 x 100 x 20 mm in a slot 60 mm wide."""
    PLANK = np.array([[x, y, z] for x in np.linspace(-0.2, 0.2, 41) for y in (0.0, 0.1) for z in (-0.01, 0.01)])      # CAD axes: length, up, thickness; the rule sees points only
    SLOT = dict(target_divider_D01=(np.array([0, -0.04, 1.0]), np.array([0.5, -0.03, 1.3])), target_cheek0_1=(np.array([0, 0.03, 1.0]), np.array([0.5, 0.04, 1.3])), target_row1_shelf=(np.array([0, -0.2, 0.99]), np.array([0.5, 0.2, 1.0])), target_header=(np.array([0, -0.2, 1.3]), np.array([0.5, 0.2, 1.31])))

    def goal(self, y, z, **kw):
        T = SP.rigid(SP.R_LEVEL, np.array([-0.3, y, z])); hand = np.array([[-0.5, 0.05, 0.0]])                 # one hand point, always outside
        return T, SP.choose(T, np.eye(4), self.PLANK, hand, self.SLOT, 0.0, SP.STOP_FRONT, (np.array([0.0, SP.STOP_FRONT]), np.array([2.0, 4.0])), **kw)

    def test_goal_is_level_in_the_middle_and_lifted_only_if_needed(self):
        T, g = self.goal(0.004, 1.030); np.testing.assert_allclose([g['yaw_deg'], g['side_mm'], g['height_mm']], [0, -4, 0], atol=1e-9)
        self.assertAlmostEqual(g['rule_margin_mm'], 20 - SP.RULE_MM['part_wall'] - SP.DRIFT * 4 - SP.MEAS_ERR, 9)   # 20 mm gap on both sides, 4 s since the image
        T, g = self.goal(0.0, 1.010); lift = g['height_mm']; self.assertAlmostEqual(10 + lift - SP.RULE_MM['part_shelf'], 20 - SP.RULE_MM['part_wall'], 9)

    def test_line_starts_at_the_pose_and_ends_at_the_goal(self):
        T, g = self.goal(0.004, 1.010, yaws=np.array([2.0])); T[:3, :3] = SP.Rot.from_rotvec([0.02, -0.01, 0.03]).as_matrix() @ T[:3, :3]; line = SP.Line(T, g, self.PLANK); R, p = line.pose([0.0, 1.0], [0.0, 0.1])
        np.testing.assert_allclose(R, [T[:3, :3], g['R']], atol=1e-12); np.testing.assert_allclose(p, [T[:3, 3], [T[0, 3] + 0.1, g['y'], g['z']]], atol=1e-12)

    def test_base_shift(self):
        from scipy.spatial.transform import Rotation as Rot
        a, b = Rot.from_euler('ZYX', [0.1, 0.02, -0.03]), np.array([0.01, -0.02, 0.003, 0.004, -0.005, 0.006]); path = dict(pelvis_pos=np.array([-0.5, 0.1, 0.75]), pelvis_quat=a.as_quat()[[3, 0, 1, 2]])
        n = Rot.from_euler('X', b[3]) * Rot.from_euler('Y', b[4]) * Rot.from_euler('Z', b[5]) * a; np.testing.assert_allclose(SP.base_shift_of(path, path['pelvis_pos'] + b[:3], n.as_quat()[[3, 0, 1, 2]]), b, atol=1e-12)

    def test_wrong_inputs_are_refused_before_the_model_is_used(self):
        ok = dict(path=dict(nominal=True, geo=None, cad=None, settings=None, knots=None, T=None, q=None, x0_row=0, stop_row=0, pelvis_pos=np.zeros(3), pelvis_quat=np.array([1.0, 0, 0, 0]), posture={}), base_shift=np.zeros(6), W_measured=np.eye(4), t_image=1.0)
        for name, kw in (('path', dict(path=None)), ('path', dict(path=dict(ok['path'], nominal=False))), ('path', dict(path={k: v for k, v in ok['path'].items() if k != 'knots'})), ('leg', dict(leg=3)), ('base_shift', dict(base_shift=None)), ('base_shift', dict(base_shift=[0, 0, 0.02])), ('base_shift', dict(base_shift=[-1e200, 0, 0, 0, 0, 0])), ('t_start', dict(t_start=0.5)), ('t_start', dict(t_start=float('nan'))), ('base_shift', dict(base_shift=np.full(6, np.nan))), ('W_measured', dict(W_measured=np.zeros((3, 3)))), ('t_image', dict(t_image=None)), ('still_s', dict(still_s=-1.0)), ('q_now', dict(leg=2))):
            with self.assertRaises(SP.PathRefusal) as c:
                SP.correct(**dict(ok, **kw))
            self.assertEqual((c.exception.rule, c.exception.body_pair), ('missing input', name))

    def test_no_environment_and_no_paths_in_the_source(self):
        with open(SP.__file__) as f:
            s = f.read()
        self.assertIsNone(re.search(r"\bos\.|import os|getenv|/home[/]|open\(|TRIM_", s))
        for f in (lambda: SP.base_shift_of(None, np.zeros(3), np.array([1.0, 0, 0, 0])), lambda: SP.plan_nominal(None, np.zeros(8), {}, np.zeros(3), np.array([1.0, 0, 0, 0]), np.eye(4))):
            self.assertRaises(SP.PathRefusal, f)


@unittest.skipIf(MISSING, 'walk 25 example skipped, missing: ' + ', '.join(MISSING))
class SlotPlan(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.geo = SP.Geometry(arm_fk.build_arm_model_from_design(ROOT), GRASP); cls.p0 = post('posture0')      # the model that the policy may use
        cls.nom = SP.plan_nominal(cls.geo, EX['q_start'], cls.p0, EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'])['path']
        cls.shift = SP.base_shift_of(cls.nom, EX['pelvis_pos1'], EX['pelvis_quat1'])
        cls.leg1 = SP.correct(cls.nom, cls.shift, EX['W1'], float(EX['t_image1']), q_now=EX['q_start'], posture=post('posture1'))

    def same(self, a, b):
        self.assertEqual(a.shape, b.shape); self.assertTrue(np.array_equal(a, b), 'largest difference %.3e' % np.abs(a - b).max())

    def refused(self, name, f, rule='missing input'):
        with self.assertRaises(SP.PathRefusal) as c:
            f()
        self.assertEqual((c.exception.rule, c.exception.body_pair), (rule, name)); return c.exception

    def leg2(self, **kw):
        a = dict(path=self.nom, base_shift=SP.base_shift_of(self.nom, EX['pelvis_pos2'], EX['pelvis_quat2']), W_measured=EX['W2'], t_image=float(EX['t_image2']), leg=2, q_now=EX['q_stop'], posture=post('posture2'))
        a.update(kw); return SP.correct(**a)

    def test_leg1_identical(self):
        r = self.leg1; self.same(r['path']['q'], EX['q_leg1']); self.assertEqual((r['path']['stop_row'], r['path']['go_row']), tuple(EX['rows1']))
        self.same(np.array([r['t_to_x0_s'], r['t_to_stop_s'], r['t_to_stop_end_s']]), EX['times1'])
        np.testing.assert_allclose([r['margins_mm'][k] for k in ('part_y+', 'part_y-', 'part_z-', 'hand')], EX['margins1'], atol=1e-6)

    def test_leg2_identical(self):
        r = self.leg2(); self.same(r['path']['q'], EX['q_leg2']); self.same(r['path']['q'][0], EX['q_stop']); self.assertIsNone(r['t_to_x0_s'])
        self.assertEqual(r['t_to_stop_s'], float(EX['time2'])); self.assertEqual(r['t_to_stop_end_s'], float(EX['time2']) + 2.5); self.assertEqual(self.leg2(still_s=1.0)['t_to_stop_end_s'], float(EX['time2']) + 1.0)
        np.testing.assert_allclose([r['margins_mm'][k] for k in ('part_y+', 'part_y-', 'part_z-', 'hand')], EX['margins2'], atol=1e-6)

    def test_scene_model_gives_the_same(self):
        geo = SP.Geometry(os.path.join(ROOT, 'g1_free.xml'), GRASP); n = SP.plan_nominal(geo, EX['q_start'], self.p0, EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'])['path']; self.same(n['q'], self.nom['q'])
        for k, v in n['checks'].items():
            self.assertAlmostEqual(v['min_mm'], self.nom['checks'][k]['min_mm'], 6); self.assertEqual(v['row'], self.nom['checks'][k]['row'])

    def test_second_call_and_ticks(self):
        r = SP.correct(self.nom, self.shift, EX['W1'], float(EX['t_image1']), q_now=EX['q_start'], posture=post('posture1')); self.same(r['path']['q'], self.leg1['path']['q'])
        self.assertEqual((r['planning_ticks'], self.leg1['planning_ticks'], SP.CORRECT_TICKS), (1000, 1000, 1000)); self.assertEqual(SP.PLAN_TICKS, 8000)

    def test_launch_time_of_leg2_contains_the_standstill(self):
        # review 2026-12-23: part lower in the hand; the launch rule must fail with the standstill counted (it passed without)
        p, R, _ = self.geo.fk(EX['q_stop'], post('posture2'), SP.rigid(SP.quat_R(EX['pelvis_quat2']), EX['pelvis_pos2'])); lower = lambda mm: SP.rigid(EX['W2'][:3, :3], EX['W2'][:3, 3] + R[0].T @ [0, 0, -1e-3 * mm])
        with self.assertRaises(SP.PathRefusal) as c:                                  # 5 mm: 4 mm deep in the index link, refused as a wrong grip already
            self.leg2(W_measured=lower(5.0))
        self.assertEqual(c.exception.rule, 'grasp_contact')
        r = self.leg2(W_measured=lower(2.5)); left = r['margins_mm']['part_z-'] - 3 - 2.0 * r['t_to_stop_end_s'] - 2; self.assertLess(left, 0); self.assertGreater(left + 2.0 * 2.5, 0)

    def test_not_a_number_in_a_joint_that_is_not_used(self):
        # review 2026-12-23, finding 1: the distance checks were left out and a path with 0.8 mm between the wrist links came back
        call = lambda **k: SP.correct(self.nom, [0, 0.005, 0, 0, 0, 0], EX['W1'], 10.0, q_now=EX['q_start'], posture=dict(post('posture1'), **k))
        for k, rule in (({}, 'wrist_links'), (dict(right_shoulder_pitch_joint=float('nan')), 'missing input'), (dict(right_shoulder_pitch_joint=0.3, waist_yaw_joint=0.1), 'wrist_links')):
            with self.assertRaises(SP.PathRefusal) as c:
                call(**k)
            self.assertEqual(c.exception.rule, rule)
        with self.assertRaises(SP.PathRefusal):                                        # the row check itself
            SP.check_rows(self.geo, self.nom['q'], dict(self.p0, left_elbow_joint=float('nan')), EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'], self.geo.part_points())

    def test_leg2_starts_at_the_stop(self):
        for q in (EX['q_start'], self.nom['q'][self.nom['x0_row'] + 30], self.nom['q'][-1]):
            with self.assertRaises(SP.PathRefusal) as c:
                self.leg2(q_now=q, still_s=1.0)
            self.assertEqual(c.exception.rule, 'leg 2 starts at the stop')

    def test_only_the_nominal_path_is_accepted(self):
        self.refused('path', lambda: self.leg2(path=self.leg1['path']))

    def test_later_start_counts(self):
        a, b = self.leg2(), self.leg2(t_start=float(EX['t_image2']) + 1.0 + 0.27)
        for r, first in ((a, 1.0), (b, 1.27)):
            self.assertAlmostEqual(r['t_to_stop_end_s'], first + r['path']['t'][-1] + 2.5, 6)
        self.same(self.leg2(t_image=1.7e9)['path']['q'], a['path']['q'])                       # the same with a time stamp in seconds since 1970
        self.same(self.leg2(t_image=15.91, t_start=16.91)['path']['q'], a['path']['q'])         # exactly one second, rounded
        for dt in (-1.0, 0.0, 0.3, 0.99):                                                      # review 2026-12-23: the time of the call instead of the time of row 0
            self.refused('t_start', lambda: self.leg2(t_start=float(EX['t_image2']) + dt))

    def test_arrays_of_the_caller_changed_later(self):
        pos, quat, W = EX['pelvis_pos0'].copy(), EX['pelvis_quat0'].copy(), EX['W0'].copy(); n = SP.plan_nominal(self.geo, EX['q_start'], self.p0, pos, quat, W)['path']; pos += [0, 0.003, 0]; quat[:] = [0, 0, 0, 1.0]; W[:] = 0
        for k, v in (('pelvis_pos', 'pelvis_pos0'), ('pelvis_quat', 'pelvis_quat0'), ('W', 'W0')):
            self.same(n[k], EX[v])

    def test_text_is_refused_by_name(self):
        for name, kw in (('still_s', dict(still_s='2.5')), ('t_start', dict(t_start='16.91')), ('t_image', dict(t_image='15.91')), ('base_shift', dict(base_shift=['0'] * 6)), ('posture left_elbow_joint', dict(posture=dict(post('posture2'), left_elbow_joint='0.1'))), ('q_now', dict(q_now=[True] * 8))):
            self.refused(name, lambda: self.leg2(**kw))

    def test_part_deep_in_a_grasp_link(self):
        W = EX['W2'].copy(); W[:3, 3] -= 0.015 * np.eye(3)[2]
        with self.assertRaises(SP.PathRefusal) as c:
            self.leg2(W_measured=W)
        self.assertEqual(c.exception.rule, 'grasp_contact'); self.assertLess(c.exception.value, -SP.GRASP_DEPTH_MM)

    def test_the_model_of_the_caller_is_not_changed(self):
        m = arm_fk.build_arm_model_from_design(ROOT); names = [n for n in dir(m) if isinstance(getattr(m, n, None), np.ndarray)]; a = {n: getattr(m, n).copy() for n in names}; self.assertGreater(len(names), 100)
        geo = SP.Geometry(m, GRASP); geo.place_part(np.array([1.0, 2, 3]), np.array([0, 1.0, 0, 0])); SP.raw_distances(geo, self.leg1['path'], [0, 50])
        self.assertEqual([n for n in names if not np.array_equal(a[n], getattr(m, n))], [])

    def test_rows_left_out_are_bounded(self):
        """Against the measurement of every row: the bound lies below the true minimum, and a rule just above the minimum is found."""
        for r in (self.leg1['path'], self.leg2()['path']):
            a = (self.geo, r['q'], r['posture'], r['pelvis_pos'], r['pelvis_quat'], r['W'], self.geo.part_points()); true = SP.check_rows(*a, every=True); part = SP.check_rows(*a); rules = {k: v['min_mm'] + 0.05 for k, v in true.items()}; tight = SP.check_rows(*a, rules=rules, slack=0.0)
            for k in true:
                self.assertLessEqual(part[k]['bound_mm'], true[k]['min_mm'] + 1e-6, k); self.assertLessEqual(true[k]['min_mm'], part[k]['min_mm'] + 1e-9, k); self.assertGreater(tight[k]['breaches'], 0, k)
            self.assertGreater(len(r['q']), part['part_wall']['measured'])
            p, R, L = (lambda o: (o[0], o[1], o[3]))(self.geo.fk(r['q'], r['posture'], SP.rigid(SP.quat_R(r['pelvis_quat']), r['pelvis_pos']), links=True)); T = np.tile(np.eye(4), (len(p), 1, 1)); T[:, :3, :3], T[:, :3, 3] = R, p; T = T @ r['W']
            bp, bf, bo = SP.Bounds(self.geo, r['posture'], self.geo.part_points()).steps(r['q'], r['posture'], SP.rigid(SP.quat_R(r['pelvis_quat']), r['pelvis_pos']), np.repeat(r['W'][None], len(p), 0)); X = self.geo.part_points()[::7]; Y = np.einsum('kij,nj->kni', T[:, :3, :3], X) + T[:, None, :3, 3]
            self.assertTrue((1e3 * np.linalg.norm(np.diff(Y, axis=0), axis=2).max(1) <= bp + 1e-9).all()); self.assertGreater(bp.max(), 0.5); m, d = self.geo.m, self.geo.d; P = []
            for i in range(0, len(p), 40):                                                      # shape centres of arm and rest of the robot, neighbouring rows
                for j in (i, min(i + 1, len(p) - 1)):
                    SP.set_row(self.geo, r['q'][j], r['posture'], r['pelvis_pos'], r['pelvis_quat'], T[j]); P.append(d.geom_xpos.copy())
                D = 1e3 * np.linalg.norm(P[-1] - P[-2], axis=1); k = min(i, len(bf) - 1); self.assertLessEqual(D[self.geo.fore].max(), bf[k] + 1e-9); self.assertLessEqual(D[self.geo.rest].max(), bo[k] + 1e-9)
            self.assertGreater(bo.max(), 0.05)

    def test_wall_clock_changes_nothing(self):
        old = SP.time.perf_counter; rng = np.random.default_rng(1)
        try:
            SP.time.perf_counter = lambda: float(rng.uniform(0, 1e6)); n = SP.plan_nominal(self.geo, EX['q_start'], self.p0, EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'])['path']; b = self.leg2(path=n)
        finally:
            SP.time.perf_counter = old
        self.same(n['q'], self.nom['q']); self.same(b['path']['q'], EX['q_leg2'])

    def test_shift_once(self):
        call = lambda y: SP.correct(self.nom, [0, y, 0, 0, 0, 0], EX['W1'], 10.0, q_now=EX['q_start'], posture=post('posture1'))['path']
        for r, y in ((call(0.002), 0.002), (self.leg2(base_shift=[0, 0.005, 0, 0, 0, 0])['path'], 0.005)):
            np.testing.assert_allclose(r['pelvis_pos'] - self.nom['pelvis_pos'], [0, y, 0], atol=1e-12); G = r['goals'][2]
            p, R, _ = self.geo.fk(r['q'][-1:], r['posture'], SP.rigid(SP.quat_R(EX['pelvis_quat0']), EX['pelvis_pos0'] + [0, y, 0])); T = SP.rigid(R[0], p[0]) @ r['W']      # from the true stand: the part ends at the goal
            np.testing.assert_allclose([T[1, 3], T[2, 3], (self.geo.part_points() @ T[0, :3]).max() + T[0, 3]], [G['y'], G['z'], SP.END_FRONT], atol=5e-5)
        with self.assertRaises(SP.PathRefusal) as c:                                                       # 5 mm in leg 1: 0.8 mm between the two wrist links
            call(0.005)
        self.assertEqual(c.exception.rule, 'wrist_links')

    def test_wrong_inputs_are_refused_by_name(self):
        nan = lambda x, i: np.where(np.arange(np.size(x)).reshape(np.shape(x)) == i, np.nan, x); c = lambda **k: lambda: SP.correct(**dict(dict(path=self.nom, base_shift=np.zeros(6), W_measured=EX['W1'], t_image=10.0), **k)); pl = lambda **k: lambda: SP.plan_nominal(**dict(dict(geo=self.geo, q_start=EX['q_start'], posture=self.p0, pelvis_pos=EX['pelvis_pos0'], pelvis_quat=EX['pelvis_quat0'], W=EX['W0']), **k))
        W = EX['W1'].copy(); W[:3, 0] *= 1.01; less = {k: v for k, v in self.p0.items() if k != 'left_elbow_joint'}
        for name, f in (('pelvis_pos', pl(pelvis_pos=None)), ('pelvis_quat', pl(pelvis_quat=None)), ('pelvis_quat', pl(pelvis_quat=[0.9, 0, 0, 0])), ('q_start', pl(q_start=EX['q_start'][:7])), ('W', pl(W=nan(EX['W0'], 3))), ('posture left_elbow_joint', pl(posture=less)), ('posture', pl(posture=None)),
                        ('base_shift', c(base_shift=nan(np.zeros(6), 0))), ('base_shift', c(base_shift=None)), ('W_measured', c(W_measured=None)), ('W_measured', c(W_measured=nan(EX['W1'], 5))), ('W_measured', c(W_measured=W)), ('t_image', c(t_image=None)), ('t_image', c(t_image=float('nan'))), ('q_now', c(q_now=nan(EX['q_start'], 2))),
                        ('q_now', c(leg=2)), ('posture', c(leg=2, q_now=EX['q_stop'])), ('posture right_shoulder_pitch_joint', c(posture=dict(self.p0, right_shoulder_pitch_joint=float('nan')))), ('posture waist_yaw_joint', pl(posture=dict(self.p0, waist_yaw_joint=float('nan')))), ('posture no_such_joint', c(posture=dict(self.p0, no_such_joint=0.0))), ('posture left_knee_joint', c(posture=dict(self.p0, left_knee_joint=10.0))), ('geo', pl(geo=None)), ('W_measured', c(W_measured=EX['W1'] + 1e200 * np.eye(4, k=1) * [[0], [0], [1], [0]])), ('leg', c(leg=3)), ('still_s', c(still_s=-1.0)), ('still_s', c(still_s=None)), ('path', c(path=None)), ('path', c(path={})), ('path', c(path={k: v for k, v in self.nom.items() if k != 'pelvis_pos'})), ('posture left_elbow_joint', c(posture=less))):
            self.refused(name, f)
        self.refused('model', lambda: SP.Geometry(mujoco.MjModel.from_xml_string('<mujoco><worldbody><body name="pelvis"/></worldbody></mujoco>'), GRASP))
        self.refused('model', lambda: SP.Geometry(None, GRASP))
        for g in (None, (), 3, 'right_hand_thumb_2_link', ('right_hand_thumb_9_link',), np.array(['x', 'y'])):
            self.refused('grasp_links', lambda: SP.Geometry(self.geo.m, g))

    def test_broken_rules_are_refused_by_name(self):
        with self.assertRaises(SP.PathRefusal) as c:                                  # stand 0.25 m further back: out of reach or a rule breaks
            SP.correct(self.nom, [-0.25, 0, 0, 0, 0, 0], EX['W1'], 10.0, q_now=EX['q_start'])
        self.assertIn(c.exception.rule, ('path solve', 'joint margin', 'smallest_sv', 'arm branch jump', 'part position on the line'), c.exception)

    def planted(self, rule, limit, bodies, below):
        old = SP.RULE_MM[rule]
        try:
            SP.RULE_MM[rule] = limit
            with self.assertRaises(SP.PathRefusal) as c:
                SP.correct(self.nom, self.shift, EX['W1'], float(EX['t_image1']), q_now=EX['q_start'], posture=post('posture1'))
        finally:
            SP.RULE_MM[rule] = old
        self.assertEqual(c.exception.rule, rule); self.assertEqual({x.split('/')[0] for x in c.exception.body_pair}, bodies); self.assertLess(c.exception.value, below)

    def test_own_link_rules_refuse(self):
        self.planted('own_links', 16.0, {'right_elbow_link', 'right_wrist_yaw_link'}, 16.0)                 # nearest pair of the example: 15.5 mm
        self.planted('wrist_links', 2.5, {'right_wrist_roll_link', 'right_wrist_yaw_link'}, 2.5)            # 1.8 mm
        self.planted('hand_links', 9.6, {'right_hand_thumb_1_link', 'right_wrist_yaw_link'}, 9.6)           # 9.4 mm
        geo = SP.Geometry(self.geo.m, GRASP[:2])                                                            # a grasp contact that the grip file does not name
        with self.assertRaises(SP.PathRefusal) as c:
            SP.plan_nominal(geo, EX['q_start'], self.p0, EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'])
        self.assertEqual(c.exception.rule, 'hand_links'); self.assertEqual({x.split('/')[0] for x in c.exception.body_pair}, {'part_S15', GRASP[2]})

    def test_every_own_pair_is_judged_or_named(self):
        """All collision pairs of forearm, wrist, hand, part with the robot by body name: in one of the three groups, or neighbour, or grasp contact."""
        g = self.geo; m = g.m; bn = lambda i: m.body(m.geom_bodyid[i]).name; root = m.body('pelvis').id; robot = [i for i in range(m.ngeom) if (m.geom_contype[i] or m.geom_conaffinity[i]) and m.body_rootid[m.geom_bodyid[i]] == root]
        judged = {frozenset((bn(a), bn(b))) for A, B, out in (g.own, g.wrist_pairs, g.in_hand) for i, a in enumerate(A) for j, b in enumerate(B) if not out[i, j]}; lost = set()
        for a in g.part + [i for i in robot if bn(i).startswith(('right_elbow', 'right_wrist', 'right_hand'))]:
            for b in robot:
                p = frozenset((bn(a), bn(b)))
                if len(p) == 2 and p not in judged:
                    lost.add(p)
        chain = ['right_shoulder_yaw_link', 'right_elbow_link', 'right_wrist_roll_link', 'right_wrist_pitch_link', 'right_wrist_yaw_link']; ok = {frozenset(x) for x in zip(chain, chain[1:])} | {frozenset(('part_S15', x)) for x in GRASP}
        palm = {n for n in {bn(i) for i in robot} if n == 'right_hand_palm_link'} | {'right_wrist_yaw_link'}; ok |= {frozenset((p, 'right_wrist_pitch_link')) for p in palm} | {frozenset(palm)}
        ok |= {frozenset((p, 'right_hand_%s_0_link' % x)) for p in palm for x in ('thumb', 'middle', 'index')} | {frozenset(('right_hand_%s_%d_link' % (x, k), 'right_hand_%s_%d_link' % (x, k + 1))) for x in ('thumb', 'middle', 'index') for k in (0, 1)}
        two = {frozenset(('right_wrist_roll_link', 'right_wrist_yaw_link')), frozenset(('right_elbow_link', 'right_wrist_pitch_link'))}; self.assertEqual({frozenset((bn(a), bn(b))) for i, a in enumerate(g.wrist_pairs[0]) for j, b in enumerate(g.wrist_pairs[1]) if not g.wrist_pairs[2][i, j]}, two)      # 1 mm: these two only
        self.assertFalse(two & {frozenset((bn(a), bn(b))) for A, B, out in (g.own, g.in_hand) for i, a in enumerate(A) for j, b in enumerate(B) if not out[i, j]}); self.assertEqual((SP.RULE_MM['own_links'], SP.RULE_MM['hand_links'], SP.RULE_MM['wrist_links']), (5.0, 5.0, 1.0))
        self.assertEqual(lost - ok, set()); self.assertIn(frozenset(('right_shoulder_roll_link', 'torso_link')), judged)


if __name__ == '__main__':
    if MISSING:
        print('SKIPPED: SlotPlan (walk 25 example), missing: ' + ', '.join(MISSING))
    unittest.main()
