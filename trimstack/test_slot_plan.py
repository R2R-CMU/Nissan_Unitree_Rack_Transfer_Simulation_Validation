"""slot_plan: a synthetic case without robot model and data (always runs), and the recorded walk 25 example (planning data of 2026-12-23,
simulator stand-ins for the measured values) with planted wrong inputs. The planner itself never sees a simulator state.
The example needs TRIM_ROOT (design files: approach.xml, scene.json, g1_free.xml) and SLOT_PLAN_EXAMPLE (the npz file, not in the
repository); what is missing is named in the skip message. Run: python -B -m trimstack.test_slot_plan"""
import inspect
import os
import re
import unittest

import mujoco
import numpy as np

from . import arm_fk
from . import slot_library as SL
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
        self.assertAlmostEqual(g['rule_margin_mm'], 20 - 3 - 2 * 4 - 2, 9)   # 20 mm gap on both sides, 4 s since the image
        T, g = self.goal(0.0, 1.010); lift = g['height_mm']; self.assertAlmostEqual(10 + lift, 20, 9)                             # shelf and walls count the same: launch rule

    def test_the_hand_keeps_its_distance(self):
        """A hand point that goes into the slot beside the part, against brute force over the side: the largest launch-rule margin, but never less than 8.1 mm at the hand."""
        P = self.PLANK @ SP.R_LEVEL.T; n = 0
        for y0, y, t in ((0.0, 0.012, 0.5), (0.0, 0.0215, 4.0), (0.003, 0.019, 0.5), (-0.004, 0.025, 7.5), (-0.008, 0.030, 5.0)):
            T = SP.rigid(SP.R_LEVEL, np.array([-0.3, y0, 1.030])); hand = SP.R_LEVEL.T @ np.array([P[:, 0].max(), y, 0.05]); g = SP.choose(T, np.eye(4), self.PLANK, hand[None], self.SLOT, 0.0, SP.STOP_FRONT, (np.array([0.0, SP.STOP_FRONT]), np.array([t, t])), yaws=np.array([0.0]))
            free = 30 - 1e3 * (y + y0); u = np.arange(-15, 15, 0.005); u = u[free - u >= 8.1 - 1e-9]; m = np.minimum(np.minimum(20 + 1e3 * y0 + u, 20 - 1e3 * y0 - u) - 3 - 2 * t - 2, free - u - 7)
            self.assertAlmostEqual(g['rule_margin_mm'], m.max(), 1); self.assertGreaterEqual(free - g['side_mm'], 8.1 - 1e-9); n += free - g['side_mm'] < 8.1 + 1e-6
        self.assertGreater(n, 0)                                                         # the hard distance was the limit at least once

    def test_too_little_room_for_the_hand_is_shared(self):
        """Hand 46 mm wide in the 60 mm slot: 8.1 mm on each side do not fit. Half the shortage on each side, not all of it on one."""
        P = self.PLANK @ SP.R_LEVEL.T; clock = (np.array([0.0, SP.STOP_FRONT]), np.array([1.0, 1.0]))
        for off in (-0.006, 0.0, 0.009):
            T = SP.rigid(SP.R_LEVEL, np.array([-0.3, off, 1.030])); hand = np.array([[P[:, 0].max(), y, 0.05] for y in (-0.023, 0.023)]) @ SP.R_LEVEL; g = SP.choose(T, np.eye(4), self.PLANK, hand, self.SLOT, 0.0, SP.STOP_FRONT, clock, yaws=np.array([0.0])); self.assertAlmostEqual(g['side_mm'] + 1e3 * off, 0, 6)

    def test_walls_during_the_lowering(self):
        """Every pose of the lowering against its own time: enough at the start and at the end, too little in between, for each wall."""
        hull = self.PLANK @ SP.R_LEVEL.T; T = np.tile(np.eye(4), (41, 1, 1)); T[:, :3, 3] = [0.2, 0, 1.05]; f = lambda T, t0: SP.lowering_walls(hull, T, self.SLOT, t0, 2.0)      # 20 mm on both sides: enough for 7.5 s
        self.assertIsNone(f(T, 5.5)); w, gap, need, k = f(T, 5.6); self.assertAlmostEqual(gap, 20, 6); self.assertAlmostEqual(need, 20.2, 6); self.assertEqual(k, 40)
        for y, wall in ((-0.004, 'target_divider_D01'), (0.004, 'target_cheek0_1')):
            X = T.copy(); X[20, 1, 3] = y; self.assertIsNone(f(X, 4.5)); w, gap, need, k = f(X, 5.0); self.assertEqual((w, k), (wall, 20)); self.assertAlmostEqual(gap, 16, 6); self.assertAlmostEqual(need, 17, 6)

    def test_line_starts_at_the_pose_and_ends_at_the_goal(self):
        T, g = self.goal(0.004, 1.010, yaws=np.array([2.0])); T[:3, :3] = SP.Rot.from_rotvec([0.02, -0.01, 0.03]).as_matrix() @ T[:3, :3]; line = SP.Line(T, g, self.PLANK); R, p = line.pose([0.0, 1.0], [0.0, 0.1])
        np.testing.assert_allclose(R, [T[:3, :3], g['R']], atol=1e-12); np.testing.assert_allclose(p, [T[:3, 3], [T[0, 3] + 0.1, g['y'], g['z']]], atol=1e-12)

    def test_base_shift(self):
        from scipy.spatial.transform import Rotation as Rot
        a, b = Rot.from_euler('ZYX', [0.1, 0.02, -0.03]), np.array([0.01, -0.02, 0.003, 0.004, -0.005, 0.006]); path = dict(pelvis_pos=np.array([-0.5, 0.1, 0.75]), pelvis_quat=a.as_quat()[[3, 0, 1, 2]])
        n = Rot.from_euler('X', b[3]) * Rot.from_euler('Y', b[4]) * Rot.from_euler('Z', b[5]) * a; np.testing.assert_allclose(SP.base_shift_of(path, path['pelvis_pos'] + b[:3], n.as_quat()[[3, 0, 1, 2]]), b, atol=1e-12)

    def test_wrong_inputs_are_refused_before_the_model_is_used(self):
        ok = dict(path=dict(nominal=True, geo=None, cad=None, settings=None, knots=None, T=None, q=None, x0_row=0, stop_row=0, row0_s=1.0, slot_s=0.5, picture_s=0.75, still_s=1.0, pelvis_pos=np.zeros(3), pelvis_quat=np.array([1.0, 0, 0, 0]), posture={}), base_shift=np.zeros(6), W_measured=np.eye(4), t_image=1.0)
        for name, kw in (('path', dict(path=None)), ('path', dict(path=dict(ok['path'], nominal=False))), ('path', dict(path={k: v for k, v in ok['path'].items() if k != 'knots'})), ('leg', dict(leg=3)), ('base_shift', dict(base_shift=None)), ('base_shift', dict(base_shift=[0, 0, 0.02])), ('base_shift', dict(base_shift=[-1e200, 0, 0, 0, 0, 0])), ('t_start', dict(t_start=0.5)), ('t_start', dict(t_start=float('nan'))), ('base_shift', dict(base_shift=np.full(6, np.nan))), ('W_measured', dict(W_measured=np.zeros((3, 3)))), ('t_image', dict(t_image=None)), ('still_s', dict(still_s=-1.0)), ('q_now', dict(leg=2))):
            with self.assertRaises(SP.PathRefusal) as c:
                SP.correct(**dict(ok, **kw))
            self.assertEqual((c.exception.rule, c.exception.body_pair), ('missing input', name))

    def test_no_environment_and_no_paths_in_the_source(self):
        with open(SP.__file__) as f:
            s = f.read()
        self.assertIsNone(re.search(r"\bos\.|import os|getenv|/home[/]|open\(|TRIM_", s))
        for f in (lambda: SP.base_shift_of(None, np.zeros(3), np.array([1.0, 0, 0, 0])), lambda: SP.plan_nominal(None, np.zeros(8), {}, np.zeros(3), np.array([1.0, 0, 0, 0]), np.eye(4), 1.0, 0.5, 0.75, 1.0)):
            self.assertRaises(SP.PathRefusal, f)


@unittest.skipIf(MISSING, 'walk 25 example skipped, missing: ' + ', '.join(MISSING))
class SlotPlan(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.geo = SP.Geometry(arm_fk.build_arm_model_from_design(ROOT), GRASP); cls.p0 = post('posture0')      # the model that the policy may use
        cls.q9 = np.r_[EX['q_start'], cls.p0[SP.LEAN]]; cls.nom = SP.plan_nominal(cls.geo, cls.q9, cls.p0, EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'], 1.0, 0.5, 0.75, 1.0)['path']
        cls.shift = SP.base_shift_of(cls.nom, EX['pelvis_pos1'], EX['pelvis_quat1'])
        cls.leg1 = SP.correct(cls.nom, cls.shift, EX['W1'], float(EX['t_image1']), q_now=cls.q9, posture=post('posture1')); cls.q_stop = cls.leg1['command'][cls.leg1['path']['stop_row']]; p = cls.leg1['path']
        cls.true = SP.check_rows(cls.geo, p['q'], p['row_posture'], p['pelvis_pos'], p['pelvis_quat'], p['W'], cls.geo.part_points(), every=True)      # every row measured, without bounds

    def same(self, a, b):
        self.assertEqual(a.shape, b.shape); self.assertTrue(np.array_equal(a, b), 'largest difference %.3e' % np.abs(a - b).max())

    def refused(self, name, f, rule='missing input'):
        with self.assertRaises(SP.PathRefusal) as c:
            f()
        self.assertEqual((c.exception.rule, c.exception.body_pair), (rule, name)); return c.exception

    def leg2(self, **kw):
        a = dict(path=self.nom, base_shift=SP.base_shift_of(self.nom, EX['pelvis_pos2'], EX['pelvis_quat2']), W_measured=EX['W2'], t_image=float(EX['t_image2']), leg=2, q_now=self.q_stop, posture=post('posture2'))
        a.update(kw); return SP.correct(**a)

    def test_rows_times_and_margins(self):
        """Measured again here, every row, without the bounds of the module."""
        for leg, r, start in ((1, self.leg1, self.q9), (2, self.leg2(), self.q_stop)):
            p, C = r['path'], r['command']; n = len(C); self.assertEqual(C.shape, (n, 9)); np.testing.assert_allclose(C[0], start, atol=1e-12); v = np.diff(np.vstack([C[:1], C, C[-1:]]), axis=0) / 0.01; self.assertLessEqual(np.abs(v).max(), 0.85); self.assertLessEqual(np.abs(np.diff(v, axis=0)).max() / 0.01, 0.80 + 1e-6)
            full = SP.check_rows(self.geo, p['q'], p['row_posture'], p['pelvis_pos'], p['pelvis_quat'], p['W'], self.geo.part_points(), every=True)
            for k, x in full.items():
                self.assertEqual(x['breaches'], 0, k); self.assertLessEqual(p['checks'][k]['bound_mm'], x['min_mm'] + 1e-6, k)
            end = p['stop_row'] if leg == 1 else n - 1; rows = np.unique(np.r_[np.arange(0, end, 5), end]); base = SP.rigid(SP.quat_R(p['pelvis_quat']), p['pelvis_pos']); m = {k: np.inf for k in r['margins_mm']}; self.assertEqual(set(m), {'part_y+', 'part_y-', 'part_z-', 'hand'}); one = lambda n: [self.geo.m.geom(n).id]
            for i in rows:
                po = SP.post_at(p['row_posture'], i); w, R, _ = self.geo.fk(p['q'][i], po, base); SP.set_row(self.geo, p['q'][i], po, p['pelvis_pos'], p['pelvis_quat'], SP.rigid(R[0], w[0]) @ p['W'])
                for k, A, B in (('part_y+', self.geo.part, one('target_cheek0_1')), ('part_y-', self.geo.part, one('target_divider_D01')), ('part_z-', self.geo.part, one('target_row1_shelf')), ('hand', self.geo.fore, self.geo.rack)):
                    m[k] = min(m[k], 1e3 * self.geo.dist(A, B)[0])
            for k in m:
                self.assertAlmostEqual(m[k], r['margins_mm'][k], 2, k)
            self.assertAlmostEqual(r['t_to_stop_s'], 1.0 + 0.01 * end, 9); self.assertAlmostEqual(r['t_to_stop_end_s'], 1.0 + 0.01 * end + (1.75 if leg == 1 else 1.0), 9)      # leg 1: 0.75 s to the second image + 1.0 s to row 0 of leg 2
            if leg == 1:
                self.assertEqual(p['go_row'] - p['stop_row'], 175); self.assertEqual(self.nom['go_row'] - self.nom['stop_row'], 175); self.assertEqual(np.ptp(C[p['stop_row']:p['go_row'] + 1], axis=0).max(), 0); self.assertAlmostEqual(r['t_to_x0_s'], 1.0 + 0.01 * int(np.argmax(p['front'] >= 0)), 9); self.assertIsNone(r['release'])
            else:
                self.assertTrue(r['release']['ok']); self.assertAlmostEqual(r['release']['goal']['t_shelf_s'], r['t_to_stop_end_s'] + SP.LOWER_S, 9); x = self.leg2(still_s=0.75); self.assertAlmostEqual(x['t_to_stop_end_s'], x['t_to_stop_s'] + 0.75, 9); self.assertAlmostEqual(x['release']['goal']['t_shelf_s'], x['t_to_stop_end_s'] + SP.LOWER_S, 9); self.assertIsNone(r['t_to_x0_s'])

    def test_bounds_against_the_nominal_path(self):
        """The reference only saves measurements: with and without it the same path, the same verdict, the same margins; its bounds lie below the measured distances."""
        rng = np.random.default_rng(2); bare = {k: v for k, v in self.nom.items() if k != 'ref'}; n = 0
        for case in range(6):
            x = np.r_[rng.uniform(-6e-3, 6e-3, 2), rng.uniform(-2e-3, 2e-3), np.radians(rng.uniform(-0.1, 0.1, 2)), np.radians(rng.uniform(-0.5, 0.5))]; W = EX['W1'].copy(); W[:3, 3] += rng.uniform(-1e-3, 1e-3, 3); po = post('posture1')
            for j in ('left_elbow_joint', 'right_hand_thumb_1_joint', 'right_hand_index_0_joint', 'waist_pitch_joint', 'left_knee_joint', 'right_ankle_pitch_joint'):
                po[j] = float(np.clip(po[j] + rng.uniform(-0.01, 0.01), *self.geo.m.joint(j).range))
            got = []
            for path in (self.nom, bare):
                try:
                    got.append(SP.correct(path, x, W, 10.0, q_now=self.q9, posture=po))
                except SP.PathRefusal as e:
                    got.append((e.rule, e.body_pair, None if e.value is None else round(e.value, 3)))
            if isinstance(got[0], tuple) or isinstance(got[1], tuple):
                self.assertEqual(got[0][:2], got[1][:2]); continue
            a, b = got; n += 1; self.same(a['command'], b['command'])
            for k in a['margins_mm']:
                self.assertAlmostEqual(a['margins_mm'][k], b['margins_mm'][k], 2)
            p = a['path']; low = self.nom['ref'].bounds(self.geo, p['q'], p['row_posture'], SP.rigid(SP.quat_R(p['pelvis_quat']), p['pelvis_pos']), W, self.geo.part_points(), self.nom['ref'].match(len(p['q']), p['stop_row'], p['go_row'], 1)); base = SP.rigid(SP.quat_R(p['pelvis_quat']), p['pelvis_pos']); G = SP._groups(self.geo); self.assertEqual(set(G), set(low))
            for i in rng.integers(0, len(p['q']), 12):
                po_ = SP.post_at(p['row_posture'], i); w, R, _ = self.geo.fk(p['q'][i], po_, base); SP.set_row(self.geo, p['q'][i], po_, p['pelvis_pos'], p['pelvis_quat'], SP.rigid(R[0], w[0]) @ W)
                for k, g in G.items():
                    self.assertLessEqual(low[k][i], 1e3 * self.geo.dist(*g)[0] + 1e-6, k)
        self.assertGreater(n, 2)

    def test_bound_with_waist_pitch_and_fingers(self):
        """Review 2026-12-23: a change of the waist pitch must not hide a motion of fingers, left arm or legs against their links (it did, up to 1.6 mm)."""
        ref = self.nom['ref']; m, d = self.geo.m, self.geo.d; f = {n: self.p0[n] + 0.01 for n in ('right_hand_index_0_joint', 'right_hand_thumb_1_joint', 'left_shoulder_pitch_joint', 'left_elbow_joint', 'left_knee_joint')}; alone = ref._other_joints(self.geo, dict(self.p0, **f)); self.assertGreater(min(alone), 0.1)

        def inside(po):                                                                              # shape centres seen from the wrist and from the torso
            SP.set_row(self.geo, self.nom['q'][0], po, self.nom['pelvis_pos'], self.nom['pelvis_quat'], np.eye(4)); w, t = (m.body(n).id for n in ('right_wrist_yaw_link', 'torso_link')); see = lambda b, G: (d.geom_xpos[G] - d.xpos[b]) @ d.xmat[b].reshape(3, 3)
            return see(w, [g for g in self.geo.fore if m.body(m.geom_bodyid[g]).name.startswith('right_hand')]), see(t, [g for g in self.geo.rest if m.body(m.geom_bodyid[g]).name.startswith('left_') and not any(x in m.body(m.geom_bodyid[g]).name for x in ('hip', 'knee', 'ankle'))])
        for pitch in np.arange(-0.03, 0.031, 0.005):
            po = dict(self.p0, waist_pitch_joint=self.p0['waist_pitch_joint'] + pitch, **f); e = ref._other_joints(self.geo, po); np.testing.assert_allclose(e, alone, rtol=0, atol=1e-9)
            for a, b, x in zip(inside(self.p0), inside(po), e):
                self.assertLessEqual(1e3 * np.linalg.norm(b - a, axis=1).max(), x + 1e-6)

    def test_every_moment_belongs_to_one_check(self):
        """Coverage table of the module: a drift that uses up a wall gap at any moment between image and end of the lowering is refused, by the launch rule up to the start of the lowering, by
        release() after it, also 0.1 s before the end; the second check starts exactly where the first one ends."""
        r = self.leg2(); p, g = r['path'], r['release']['goal']; end, full = r['t_to_stop_end_s'], r['t_to_stop_s']; self.assertAlmostEqual(g['t_shelf_s'] - SP.LOWER_S, end, 9); self.assertAlmostEqual(end - full, self.nom['still_s'], 9); pin = dict(yaws=(g['yaw_deg'],) * 2, sides=(g['side_mm'],) * 2)
        o = SP.release(self.geo, p, g['t_shelf_s'], **pin); self.assertTrue(o['ok'], o['rule']); po = SP.post_at(p['row_posture'], -1); base = SP.rigid(SP.quat_R(p['pelvis_quat']), p['pelvis_pos']); hull, slot = p['cad'].hull, p['cad'].slot; y0, y1 = slot['target_divider_D01'][1][1], slot['target_cheek0_1'][0][1]

        def parts(q, po):
            w, R, _ = self.geo.fk(q, po, base); T = np.tile(np.eye(4), (len(q), 1, 1)); T[:, :3, :3], T[:, :3, 3] = R, w; return T @ p['W']

        def gaps(T):                                                                                # both walls, measured on the rows of the arm
            y = np.einsum('kj,nj->kn', T[:, 1, :3], hull) + T[:, 1, 3][:, None]; return 1e3 * np.stack([y.min(1) - y0, y1 - y.max(1)])
        A, B = parts(p['q'], p['row_posture']), parts(o['q'], po); self.assertAlmostEqual((len(B) - 1) * 0.01, SP.LOWER_S, 9); GA, GB = gaps(A), gaps(B); tA, tB = full - (len(A) - 1 - np.arange(len(A))) * 0.01, end + np.arange(len(B)) * 0.01; self.assertAlmostEqual(tA[0], 1.0, 9)

        def verdicts(wall, loss):                                                                   # the wall stands nearer by loss: what the drift has used up
            s = dict(slot); k = ('target_divider_D01', 'target_cheek0_1')[wall]; s[k] = tuple(np.array(x) + [0, (1e-3 if wall == 0 else -1e-3) * loss, 0] for x in slot[k]); return GA[wall].min() - loss - 5 - 2 * end < 0, SP.lowering_walls(hull, B[::5], s, end, SP.LOWER_S)
        for wall in (0, 1):
            free = min((GA[wall] - 5 - 2 * end).min(), (GB[wall] - 5 - 2 * tB).min()); self.assertGreater(free, 0); a, b = verdicts(wall, free - 0.05); self.assertFalse(a); self.assertIsNone(b)
            for t in np.r_[np.arange(0, end + SP.LOWER_S, 0.1), end + SP.LOWER_S - 0.1, end + SP.LOWER_S]:
                have = GB[wall][np.abs(tB - t).argmin()] if t > end else GA[wall][np.abs(tA - t).argmin()]      # before row 0: the pose of row 0; standstill: the last row
                a, b = verdicts(wall, have - 5 - 2 * t + 0.05); self.assertTrue(b is not None if t > end + 1e-9 else a, (wall, t))
        k = int(np.abs(tB - (end + SP.LOWER_S - 0.1)).argmin()); late = GB[0][k] - 5 - 2 * tB[k] + 0.05; q = dict(p, cad=SP.copy.copy(p['cad'])); q['cad'].slot = dict(slot, target_divider_D01=tuple(np.array(x) + [0, 1e-3 * late, 0] for x in slot['target_divider_D01']))
        x = SP.release(self.geo, q, g['t_shelf_s'], lowering=False, **pin); self.assertFalse(x['ok']); self.assertIn(x['rule'], ('wall gap at the release', 'wall gap during the lowering'))

    def test_scene_model_gives_the_same(self):
        geo = SP.Geometry(os.path.join(ROOT, 'g1_free.xml'), GRASP); n = SP.plan_nominal(geo, self.q9, self.p0, EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'], 1.0, 0.5, 0.75, 1.0)['path']; self.same(n['q'], self.nom['q'])
        for k, v in n['checks'].items():
            self.assertAlmostEqual(v['min_mm'], self.nom['checks'][k]['min_mm'], 6); self.assertEqual(v['row'], self.nom['checks'][k]['row'])

    def test_second_call_and_ticks(self):
        r = SP.correct(self.nom, self.shift, EX['W1'], float(EX['t_image1']), q_now=self.q9, posture=post('posture1')); self.same(r['path']['q'], self.leg1['path']['q'])
        self.assertEqual((r['planning_ticks'], self.leg1['planning_ticks']), (500, 500)); self.assertEqual(SP.PLAN_TICKS, 8000); self.assertFalse(hasattr(SP, 'CORRECT_TICKS'))

    def test_the_slot_is_an_input(self):
        c = lambda **k: SP.correct(self.nom, self.shift, EX['W1'], float(EX['t_image1']), q_now=self.q9, posture=post('posture1'), **k); a, b = c(slot_s=0.8), c(row0_s=0.75, slot_s=0.25)
        self.assertEqual((a['planning_ticks'], b['planning_ticks']), (800, 250)); self.assertAlmostEqual(a['t_to_stop_s'] - 0.01 * a['path']['stop_row'], 1.0, 9); self.assertAlmostEqual(b['t_to_stop_s'] - 0.01 * b['path']['stop_row'], 0.75, 9)
        for k in (dict(slot_s=1.2), dict(slot_s=-0.1), dict(slot_s=0.0), dict(slot_s='0.5'), dict(slot_s=float('nan')), dict(row0_s=0.3)):          # longer than the time to row 0, also when only that is shortened
            self.refused('slot_s', lambda: c(**k))
        self.assertEqual((b['path']['go_row'] - b['path']['stop_row'], round(b['t_to_stop_end_s'] - b['t_to_stop_s'], 9)), (150, 1.5))                        # shorter time to row 0: the stop is shorter too
        self.assertAlmostEqual(c(picture_s=1.5)['t_to_stop_end_s'], self.leg1['t_to_stop_s'] + 2.5, 1); self.refused('picture_s', lambda: c(picture_s=-1.0))
        self.refused('picture_s', lambda: SP.plan_nominal(self.geo, self.q9, self.p0, EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'], 1.0, 0.5, -0.1, 1.0))
        for k in (dict(row0_s=1.0, slot_s=0.5, still_s=1.0), dict(row0_s=1.0, picture_s=0.5, still_s=1.0), dict(slot_s=0.5, picture_s=0.5, still_s=1.0), dict(row0_s=1.0, slot_s=0.5, picture_s=0.5)):                                     # no default for the nominal path
            self.assertRaises(TypeError, lambda: SP.plan_nominal(self.geo, self.q9, self.p0, EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'], **k))

    def test_launch_time_of_leg2_contains_the_standstill(self):
        # review 2026-12-23: part lower in the hand; the launch rule must fail with the standstill counted (it passed without)
        p, R, _ = self.geo.fk(self.q_stop[:8], post('posture2'), SP.rigid(SP.quat_R(EX['pelvis_quat2']), EX['pelvis_pos2'])); lower = lambda mm: SP.rigid(EX['W2'][:3, :3], EX['W2'][:3, 3] + R[0].T @ [0, 0, -1e-3 * mm])
        with self.assertRaises(SP.PathRefusal) as c:                                  # 5 mm: 4 mm deep in the index link, refused as a wrong grip already
            self.leg2(W_measured=lower(5.0))
        self.assertEqual(c.exception.rule, 'grasp_contact')
        r = self.leg2(W_measured=lower(2.5), still_s=2.5, release_rule=None); left = r['margins_mm']['part_z-'] - 3 - 2.0 * r['t_to_stop_end_s'] - 2; self.assertLess(left, 0); self.assertGreater(left + 2.0 * 2.5, 0)

    def test_not_a_number_in_a_joint_that_is_not_used(self):
        # review 2026-12-23, finding 1: the distance checks were left out and a path with 0.8 mm between the wrist links came back
        call = lambda **k: SP.correct(self.nom, self.shift, EX['W1'], 10.0, q_now=self.q9, posture=dict(post('posture1'), **k)); old = SP.RULE_MM['wrist_links']
        try:
            SP.RULE_MM['wrist_links'] = self.true['wrist_links']['min_mm'] + 0.5                   # a path that breaks a distance rule
            for k, rule in (({}, 'wrist_links'), (dict(right_shoulder_pitch_joint=float('nan')), 'missing input'), (dict(right_shoulder_pitch_joint=0.3, waist_yaw_joint=0.1), 'wrist_links')):
                with self.assertRaises(SP.PathRefusal) as c:
                    call(**k)
                self.assertEqual(c.exception.rule, rule)
        finally:
            SP.RULE_MM['wrist_links'] = old
        with self.assertRaises(SP.PathRefusal):                                        # the row check itself
            SP.check_rows(self.geo, self.nom['q'], dict(self.p0, left_elbow_joint=float('nan')), EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'], self.geo.part_points())

    def test_leg2_starts_at_the_stop(self):
        for q in (self.q9, SP.command(self.nom)[self.nom['x0_row'] + 30], SP.command(self.nom)[-1]):
            with self.assertRaises(SP.PathRefusal) as c:
                self.leg2(q_now=q, still_s=1.0)
            self.assertEqual(c.exception.rule, 'leg 2 starts at the stop')

    def test_longest_wait_before_the_second_image(self):
        """picture_max_s is the wait at which the launch rule of leg 1 is used up; it does not depend on the wait given except through the goals; none for leg 2."""
        a = SP.correct(self.nom, np.zeros(6), EX['W1'], 10.0); m = min(a['margins_mm'][k] for k in ('part_y+', 'part_y-', 'part_z-')); self.assertAlmostEqual(m - 3 - 2 - 2 * (a['t_to_stop_s'] + a['picture_max_s'] + self.nom['row0_s']), 0, 9)
        self.assertAlmostEqual(a['t_to_stop_end_s'] - a['t_to_stop_s'], self.nom['picture_s'] + self.nom['row0_s'], 9); self.assertIsNone(self.leg2()['picture_max_s'])

    def test_times_have_no_default(self):
        for f in (SP.choose_goals, SP.plan, SP._search, SP._nominal, SP._correct, SP.plan_nominal, SL.adapt, SL.make_entry, SL.launch_left):
            for n, v in inspect.signature(f).parameters.items():
                if n in ('latency', 'hold_s', 'row0_s', 'slot_s', 'picture_s', 'still_s'):
                    self.assertIs(v.default, inspect.Parameter.empty, '%s: %s' % (f.__name__, n))

    def test_library_note_for_a_short_wait(self):
        """_judge(): a path that keeps leg 1 only with a shorter wait stays, with a note; below 0.5 s, or with leg 2 or the hand short, it is refused."""
        keep = SL.launch_left, SP.nominal_refusal
        try:
            SP.nominal_refusal = lambda *a: None
            for one, two, hand, bad, note in ((0.5, 0.4, 1.0, None, None), (-1.0, 0.4, 1.0, None, 'leg 1 only up to 1.00 s'), (-1.99, 0.4, 1.0, None, 'leg 1 only up to 0.50 s'), (-2.01, 0.4, 1.0, 'launch rule leg 1', None), (0.5, -0.1, 1.0, 'launch rule leg 2', None), (0.5, 0.4, -0.1, 'launch rule leg 1', None)):
                SL.launch_left = lambda *a: {1: dict(part=one, hand=hand), 2: dict(part=two, hand=1.0)}; s = {}; b, L, left = SL._judge(None, s, {}, np.zeros(3), np.array([1.0, 0, 0, 0]), np.eye(4), None, None, 2.0, 1.5, 1.0); self.assertEqual(b and b[0], bad); self.assertAlmostEqual(s['picture_max_s'], 1.5 + one / 2, 9); self.assertAlmostEqual(left, min(one, two, hand, 1.0), 9)
                if bad is None:
                    self.assertEqual(s['note'], note)
        finally:
            SL.launch_left, SP.nominal_refusal = keep

    def test_nominal_path_from_a_library_entry(self):
        """No search with an entry: same lean and arm branch, all rules kept, usable for both legs; a wrong entry is refused by name, one that breaks a rule too."""
        call = lambda e, **k: SP.plan_nominal(self.geo, self.q9, self.p0, EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'], 1.0, 0.5, 0.75, 1.0, entry=e, **k); n = self.nom; e = dict(lean=n['lean'], stage2={k: n[k] for k in ('knots', 'tau', 'T')}); real = SP._search

        def no_search(*a, **k):
            raise AssertionError('search started')
        try:
            SP._search = no_search; o = call(e)['path']; self.assertEqual(o['lean'], n['lean']); self.assertTrue(all(not c['breaches'] for c in o['checks'].values())); self.assertLess(np.abs(o['q'][-1] - n['q'][-1]).max(), SP.Settings.jump); self.assertTrue(o['release']['ok'])
            a = SP.correct(o, np.zeros(6), EX['W1'], 10.0); self.assertEqual(SP.correct(o, np.zeros(6), EX['W1'], 10.0, leg=2, q_now=SP.command(a['path'])[a['path']['stop_row']], posture=self.p0)['path']['ok'], True)
            for f in ({}, dict(e, lean=np.nan), dict(e, lean=0.2), dict(e, lean=None), dict(e, stage2=dict(e['stage2'], T=np.zeros(2))), dict(e, stage2=dict(e['stage2'], knots={1: n['knots'][1]})), dict(e, stage2=dict(e['stage2'], knots={1: n['knots'][1], 2: np.full_like(n['knots'][2], np.nan)})), dict(e, stage2=dict(e['stage2'], tau={1: n['tau'][1], 2: 1.0})), dict(e, stage2=dict(e['stage2'], tau={1: n['tau'][1], 2: n['tau'][2][:-1]})), 5):
                with self.assertRaises(SP.PathRefusal) as c:
                    call(f)
                self.assertEqual(c.exception.rule, 'missing input'); self.assertIn('entry', c.exception.body_pair)
            keep = SP.nominal_refusal
            try:
                SP.nominal_refusal = lambda *a, **k: ('own_links', ('a', 'b'), 1.0, 5.0, 7)
                with self.assertRaises(SP.PathRefusal) as c:
                    call(e)
                self.assertEqual((c.exception.rule, c.exception.value, c.exception.row), ('own_links', 1.0, 7))
            finally:
                SP.nominal_refusal = keep
            self.assertGreaterEqual(o['end_sole_mm'], SP.END_SOLE_MM); keep = SP.sole_split                       # load split at full depth: also for a path without a search
            try:
                SP.sole_split = lambda geo: 19.9
                with self.assertRaises(SP.PathRefusal) as c:
                    call(e)
                self.assertEqual((c.exception.rule, c.exception.value, c.exception.limit), ('load split at full depth', 19.9, 20.0))
            finally:
                SP.sole_split = keep
        finally:
            SP._search = real

    def test_only_the_nominal_path_is_accepted(self):
        self.refused('path', lambda: self.leg2(path=self.leg1['path']))

    def test_later_start_counts(self):
        a, b = self.leg2(), self.leg2(t_start=float(EX['t_image2']) + 1.0 + 0.27)
        for r, first in ((a, 1.0), (b, 1.27)):
            self.assertAlmostEqual(r['t_to_stop_end_s'], first + r['path']['t'][-1] + 1.0, 6)
        self.same(self.leg2(t_image=1.7e9)['path']['q'], a['path']['q'])                       # the same with a time stamp in seconds since 1970
        self.same(self.leg2(t_image=15.91, t_start=16.91)['path']['q'], a['path']['q'])         # exactly one second, rounded
        for dt in (-1.0, 0.0, 0.3, 0.99):                                                      # review 2026-12-23: the time of the call instead of the time of row 0
            self.refused('t_start', lambda: self.leg2(t_start=float(EX['t_image2']) + dt))

    def test_arrays_of_the_caller_changed_later(self):
        pos, quat, W = EX['pelvis_pos0'].copy(), EX['pelvis_quat0'].copy(), EX['W0'].copy(); n = SP.plan_nominal(self.geo, self.q9, self.p0, pos, quat, W, 1.0, 0.5, 0.75, 1.0)['path']; pos += [0, 0.003, 0]; quat[:] = [0, 0, 0, 1.0]; W[:] = 0
        for k, v in (('pelvis_pos', 'pelvis_pos0'), ('pelvis_quat', 'pelvis_quat0'), ('W', 'W0')):
            self.same(n[k], EX[v])

    def test_text_is_refused_by_name(self):
        for name, kw in (('still_s', dict(still_s='2.5')), ('t_start', dict(t_start='16.91')), ('t_image', dict(t_image='15.91')), ('base_shift', dict(base_shift=['0'] * 6)), ('posture left_elbow_joint', dict(posture=dict(post('posture2'), left_elbow_joint='0.1'))), ('q_now', dict(q_now=[True] * 9))):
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
            SP.time.perf_counter = lambda: float(rng.uniform(0, 1e6)); n = SP.plan_nominal(self.geo, self.q9, self.p0, EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'], 1.0, 0.5, 0.75, 1.0)['path']; b = self.leg2(path=n)
        finally:
            SP.time.perf_counter = old
        self.same(n['q'], self.nom['q']); self.same(b['path']['q'], self.leg2()['path']['q'])

    def test_shift_once(self):
        call = lambda y: SP.correct(self.nom, [0, y, 0, 0, 0, 0], EX['W1'], 10.0, q_now=self.q9, posture=post('posture1'))['path']
        for r, y in ((call(0.002), 0.002), (self.leg2(base_shift=[0, 0.005, 0, 0, 0, 0])['path'], 0.005)):
            np.testing.assert_allclose(r['pelvis_pos'] - self.nom['pelvis_pos'], [0, y, 0], atol=1e-12); G = r['goals'][2]
            p, R, _ = self.geo.fk(r['q'][-1:], r['posture'], SP.rigid(SP.quat_R(EX['pelvis_quat0']), EX['pelvis_pos0'] + [0, y, 0])); T = SP.rigid(R[0], p[0]) @ r['W']      # from the true stand: the part ends at the goal
            np.testing.assert_allclose([T[1, 3], T[2, 3], (self.geo.part_points() @ T[0, :3]).max() + T[0, 3]], [G['y'], G['z'], SP.END_FRONT], atol=5e-5)

    def test_wrong_inputs_are_refused_by_name(self):
        nan = lambda x, i: np.where(np.arange(np.size(x)).reshape(np.shape(x)) == i, np.nan, x); c = lambda **k: lambda: SP.correct(**dict(dict(path=self.nom, base_shift=np.zeros(6), W_measured=EX['W1'], t_image=10.0), **k)); pl = lambda **k: lambda: SP.plan_nominal(**dict(dict(geo=self.geo, q_start=self.q9, posture=self.p0, pelvis_pos=EX['pelvis_pos0'], pelvis_quat=EX['pelvis_quat0'], W=EX['W0'], row0_s=1.0, slot_s=0.5, picture_s=0.75, still_s=1.0), **k))
        W = EX['W1'].copy(); W[:3, 0] *= 1.01; less = {k: v for k, v in self.p0.items() if k != 'left_elbow_joint'}
        for name, f in (('pelvis_pos', pl(pelvis_pos=None)), ('pelvis_quat', pl(pelvis_quat=None)), ('pelvis_quat', pl(pelvis_quat=[0.9, 0, 0, 0])), ('q_start', pl(q_start=EX['q_start'])), ('W', pl(W=nan(EX['W0'], 3))), ('posture left_elbow_joint', pl(posture=less)), ('posture', pl(posture=None)),
                        ('base_shift', c(base_shift=nan(np.zeros(6), 0))), ('base_shift', c(base_shift=None)), ('W_measured', c(W_measured=None)), ('W_measured', c(W_measured=nan(EX['W1'], 5))), ('W_measured', c(W_measured=W)), ('t_image', c(t_image=None)), ('t_image', c(t_image=float('nan'))), ('q_now', c(q_now=nan(self.q9, 2))),
                        ('q_now', c(leg=2)), ('posture', c(leg=2, q_now=self.q_stop)), ('posture right_shoulder_pitch_joint', c(posture=dict(self.p0, right_shoulder_pitch_joint=float('nan')))), ('posture waist_yaw_joint', pl(posture=dict(self.p0, waist_yaw_joint=float('nan')))), ('posture no_such_joint', c(posture=dict(self.p0, no_such_joint=0.0))), ('posture left_knee_joint', c(posture=dict(self.p0, left_knee_joint=10.0))), ('geo', pl(geo=None)), ('W_measured', c(W_measured=EX['W1'] + 1e200 * np.eye(4, k=1) * [[0], [0], [1], [0]])), ('leg', c(leg=3)), ('still_s', c(still_s=-1.0)), ('still_s', pl(still_s=None)), ('still_s', pl(still_s=-0.5)), ('still_s', pl(still_s=float('nan'))), ('path', c(path={k: v for k, v in self.nom.items() if k != 'still_s'})), ('path', c(path=None)), ('path', c(path={})), ('path', c(path={k: v for k, v in self.nom.items() if k != 'pelvis_pos'})), ('posture left_elbow_joint', c(posture=less))):
            self.refused(name, f)
        self.refused('model', lambda: SP.Geometry(mujoco.MjModel.from_xml_string('<mujoco><worldbody><body name="pelvis"/></worldbody></mujoco>'), GRASP))
        self.refused('model', lambda: SP.Geometry(None, GRASP))
        for g in (None, (), 3, 'right_hand_thumb_2_link', ('right_hand_thumb_9_link',), np.array(['x', 'y'])):
            self.refused('grasp_links', lambda: SP.Geometry(self.geo.m, g))

    def test_broken_rules_are_refused_by_name(self):
        with self.assertRaises(SP.PathRefusal) as c:                                  # stand 0.25 m further back: out of reach or a rule breaks
            SP.correct(self.nom, [-0.25, 0, 0, 0, 0, 0], EX['W1'], 10.0, q_now=self.q9)
        self.assertIn(c.exception.rule, ('path solve', 'joint margin', 'smallest_sv', 'arm branch jump', 'part position on the line'), c.exception)

    def planted(self, rule, limit, bodies, below):
        """The same path, only the limit of the check is raised (the goals are chosen with the module's limits)."""
        with self.assertRaises(SP.PathRefusal) as c:
            SP.correct(dict(self.nom, rules=dict(SP.RULE_MM, **{rule: limit})), self.shift, EX['W1'], float(EX['t_image1']), q_now=self.q9, posture=post('posture1'))
        self.assertEqual(c.exception.rule, rule); self.assertEqual({x.split('/')[0] for x in c.exception.body_pair}, bodies); self.assertLess(c.exception.value, below)

    def test_own_link_rules_refuse(self):
        for rule in SP.RULE_MM:                                                                              # every distance rule: a limit 0.2 mm above the measured minimum must refuse and name the pair
            v = self.true[rule]; limit, bodies = v['min_mm'] + 0.2, {x.split('/')[0] for x in v['pair']}
            if v['min_mm'] < 40:
                self.planted(rule, limit, bodies, limit); continue
            p = self.leg1['path']; i = v['row']; cut = slice(max(0, i - 2), i + 3); po = {k: (x[cut] if np.ndim(x) else x) for k, x in p['row_posture'].items()}      # far pairs: only the rows around the minimum, a whole path would take minutes
            low = self.nom['ref'].bounds(self.geo, p['q'], p['row_posture'], SP.rigid(SP.quat_R(p['pelvis_quat']), p['pelvis_pos']), p['W'], self.geo.part_points(), self.nom['ref'].match(len(p['q']), p['stop_row'], p['go_row'], 1)); self.assertLess(low[rule][i], limit)
            o = SP.check_rows(self.geo, p['q'][cut], po, p['pelvis_pos'], p['pelvis_quat'], p['W'], self.geo.part_points(), groups=(rule,), rules=dict(SP.RULE_MM, **{rule: limit}), low={k: x[cut] for k, x in low.items()})[rule]; self.assertGreater(o['breaches'], 0); self.assertEqual({x.split('/')[0] for x in o['pair']}, bodies)
        geo = SP.Geometry(self.geo.m, GRASP[:2])                                                            # a grasp contact that the grip file does not name
        with self.assertRaises(SP.PathRefusal) as c:
            SP.plan_nominal(geo, self.q9, self.p0, EX['pelvis_pos0'], EX['pelvis_quat0'], EX['W0'], 1.0, 0.5, 0.75, 1.0)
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
