"""Run B parts: stage 1 file, stand odometry, arm feedforward, path law. No simulation step. Needs TRIM_ROOT.
The proof against the bench runs when RUN_B_BENCH_REF names the reference (npz made by the frozen bench module: q0, v, u_prev, com_w, mp, u, blend_off,
tab_*) and RUN_B_BENCH_PATH the path file of the bench. Run: python -B -m trimstack.test_run_b_parts"""
import copy
import hashlib
import io
import itertools
import os
import tempfile
import unittest
from unittest import mock

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from . import armhold_law as AH
from . import run_b_parts as RP
from .run_b_flow import is_rule

ROOT = os.environ.get('TRIM_ROOT')
M = mj.MjModel.from_xml_path(os.path.join(ROOT, 'approach.xml')) if ROOT else None
REF, BENCH = os.environ.get('RUN_B_BENCH_REF'), os.environ.get('RUN_B_BENCH_PATH')
AQ = None if M is None else np.array([M.joint(n).qposadr[0] - 7 for n in RP.PATH_JOINTS])
KG, COM = .135, np.array([.006, .014, .007])


def stand():
    """A posture with bent knees and both soles flat: hip pitch -a, knee 2a, ankle pitch -a."""
    j = np.zeros(43)
    for side in ('left', 'right'):
        for n, v in (('hip_pitch', -.2), ('knee', .4), ('ankle_pitch', -.2)):
            j[M.joint('%s_%s_joint' % (side, n)).qposadr[0] - 7] = v
    j[AQ] = [.2, -.3, .1, .6, 0., .1, 0., .02]
    return j


def pelvis(joints, imu):
    from .foot_flat import FootFlat
    from .insert_cont import own_pelvis
    return own_pelvis(FootFlat(M), joints, imu)


def ramp(q, dq, s, still=0.):
    n = int(round(s * 100)); u = np.r_[np.linspace(0, 1, n + 1), np.ones(int(round(still * 100)))]; w = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5      # no acceleration at both ends
    return np.arange(len(u)) * .01, q + w[:, None] * dq


def short_paths(q):
    t1, q1 = ramp(q, np.full(8, .05), 1.)
    ta, qa = ramp(q1[-1], np.full(8, .03), .6, .5); tb, qb = ramp(qa[-1], np.full(8, -.02), .8)
    return dict(t=t1, q=q1), dict(t=np.arange(len(qa) + len(qb) - 1) * .01, q=np.vstack([qa, qb[1:]]), stop_row=60, go_row=110)


@unittest.skipIf(M is None, 'TRIM_ROOT unset')
class Parts(unittest.TestCase):
    IMU = np.array([1., 0., 0., 0.])

    def file(self, **change):
        q = np.random.default_rng(1).normal(size=8) * .2; t, rows = ramp(q, np.full(8, .1), .5, .4)
        names = list(RP.PATH_JOINTS)[::-1]
        d = dict(t=t + 3., q=rows[:, ::-1], joint_names=np.array(names), stop_reached_t=np.array(3.5), W=np.eye(4), base_ref_pos=np.tile([-.5, 0., .78], (len(t), 1)),
                 base_ref_quat=np.tile([1., 0, 0, 0], (len(t), 1)))
        d.update(change); b = io.BytesIO(); np.savez(b, **d); b = b.getvalue()
        return b, hashlib.sha256(b).hexdigest(), q

    def test_stage1_file(self):
        data, h, q = self.file()
        s = RP.stage1_rows(data, h)
        self.assertEqual((len(s['t']), s['t'][0]), (51, 0.))                           # cut at the stop, columns by name
        self.assertTrue(np.allclose(s['q'][0], q) and np.allclose(s['q'][-1], q + .1))
        self.assertIn('development, path for one stand', s['label'])
        for bad in ('0' * 64, '', None, h[:16]):
            with self.assertRaisesRegex(ValueError, 'sha256'):
                RP.stage1_rows(data, bad)
        for change, text in ((dict(joint_names=np.array(['x'] * 8)), 'joint names'), (dict(stop_reached_t=np.array(3.3)), 'still move'), (dict(t=np.zeros(91)), 'rows invalid')):
            with self.assertRaisesRegex(ValueError, text):
                RP.stage1_rows(*self.file(**change)[:2])

    def test_stand_and_part_pose_are_of_one_moment(self):
        spread = dict(W_spread_axis_mm=[2.] * 3, W_spread_axis_deg=[.3] * 3, B_spread_axis_mm=[1., 1., 2.], B_spread_axis_deg=[.2] * 3)

        def load(**times):
            data, h, _ = self.file(**{k: np.array(v) for k, v in dict(spread, **times).items() if v is not None})
            with tempfile.TemporaryDirectory() as d:
                p = os.path.join(d, 'stage1.npz')
                with open(p, 'wb') as f:
                    f.write(data)
                return RP.load_stage1(p, h)
        self.assertEqual((lambda s: (s['t_stand_s'], s['t_part_s']))(load(t_stand_s=42.0, t_part_s=42.1)), (42.0, 42.1))
        for times, text in ((dict(t_stand_s=30.04, t_part_s=33.), 'not from one moment'), (dict(t_stand_s=42.0, t_part_s=41.89), 'not from one moment'),
                            (dict(t_stand_s=42.), 'missing'), (dict(t_part_s=42.), 'missing'), ({}, 'missing'), (dict(t_stand_s=np.nan, t_part_s=42.), 'missing')):
            with self.assertRaisesRegex(ValueError, text):
                load(**times)
        now = dict(t_stand_s=42., t_part_s=42.); load(W_spread_axis_mm=[1.8, 2., 9.], W_spread_axis_deg=[.1] * 3, **now)
        for change, text in ((dict(W_spread_axis_mm=None), 'W_spread_axis_mm missing'), (dict(W_spread_axis_deg=None), 'W_spread_axis_deg missing'), (dict(W_spread_axis_mm=3.46), 'missing'),
                             (dict(W_spread_axis_mm=[2., 1.7, 2.]), r'covers \[2.0, 1.7, 2.0\] mm .*needs 1.8'), (dict(W_spread_axis_deg=[.3, .3, .09]), r'covers \[0.3, 0.3, 0.09\] deg'), (dict(W_spread_axis_deg=[.3, np.nan, .3]), 'missing'),
                             (dict(B_spread_axis_mm=None), 'B_spread_axis_mm missing'), (dict(B_spread_axis_deg=None), 'B_spread_axis_deg missing'),
                             (dict(B_spread_axis_mm=[1., 1., 1.3]), 'B_spread_axis_mm'), (dict(B_spread_axis_mm=[.3, 1., 2.]), 'B_spread_axis_mm'), (dict(B_spread_axis_deg=[.2, 0., .2]), 'B_spread_axis_deg')):
            with self.assertRaisesRegex(ValueError, text):
                load(**dict(now, **change))

    def test_every_bad_file_is_refused_by_name(self):
        def refused(text, **change):
            with self.assertRaisesRegex(ValueError, '^stage 1 file refused: ' + text):
                RP.stage1_rows(*self.file(**change)[:2])
        bad = np.eye(4); bad[0, 3] = np.nan
        for text, change in (('part pose', dict(W=bad)), ('part pose', dict(W=np.eye(3))), ('part pose', dict(base_ref_pos=np.full((5, 3), np.nan))), ('IndexError', dict(q=np.zeros(8))),
                             ('.*', dict(t_stand_s=[1., 2.])), ('.*', dict(stop_reached_t=np.zeros(3))), ('.*', dict(joint_names=np.array(3)))):
            refused(text, **change)
        z = dict(np.load(io.BytesIO(self.file()[0])))
        for k in z:                                                                          # each key that the older files have is needed
            b = io.BytesIO(); np.savez(b, **{a: v for a, v in z.items() if a != k}); b = b.getvalue()
            with self.assertRaisesRegex(ValueError, '^stage 1 file refused: KeyError'):
                RP.stage1_rows(b, hashlib.sha256(b).hexdigest())
        with self.assertRaisesRegex(ValueError, 'stage 1 file refused: FileNotFoundError'):
            RP.load_stage1('', '0' * 64)

    def test_odometry_finds_a_known_movement_over_planted_feet(self):
        """Joints of the moved pelvis from inverse kinematics of the legs with the feet fixed. The axes of the policy differ from those of the rack by a yaw of
        40 deg; the policy attitude at the rest record is level in the first case and leans and turns in the second one."""
        for start in ((0., 0., 0.), (12., -3., 2.)):
            self.odometry(Rot.from_euler('zyx', start, degrees=True))

    def odometry(self, A0):
        from .standlqr import FOOT_BODIES, LEG_NAMES
        from .tablelaw import leg_ik_warm
        d = mj.MjData(M); j = stand(); q = np.zeros(M.nq); q[7:50] = j; q[3:7] = RP._wxyz(A0); q[2] = .75; d.qpos[:] = q; mj.mj_kinematics(M, d)
        pf = [d.xpos[M.body(b).id].copy() for b in FOOT_BODIES]; rf = [Rot.from_matrix(d.xmat[M.body(b).id].reshape(3, 3)) for b in FOOT_BODIES]
        adr = np.array([M.joint(n).qposadr[0] for n in LEG_NAMES]); dof = np.array([M.joint(n).dofadr[0] for n in LEG_NAMES]); jid = [M.joint(n).id for n in LEG_NAMES]
        move, turn = np.array([.012, -.008, -.004]), Rot.from_euler('zyx', [1.5, .6, -.4], degrees=True)
        q2 = q.copy(); q2[:3] += move; q2[3:7] = RP._wxyz(turn * A0); x = q[adr].copy()
        for _ in range(8):
            x, res = leg_ik_warm(M, d, q2, pf, rf, x, adr, dof, M.jnt_range[jid, 0], M.jnt_range[jid, 1])
        self.assertLess(res, 1e-6)
        j2 = j.copy(); j2[adr - 7] = x
        yaw = Rot.from_euler('z', 40., degrees=True); p0 = np.array([-.49, -.045, .784])
        o = RP.StandOdometry(M, lambda path, p, a: np.r_[p - path['pelvis_pos'], 0, 0, 0])
        with self.assertRaisesRegex(RuntimeError, 'before the rest record'):
            o.pose(j, q[3:7])
        o.anchor(dict(x=p0[0], y=p0[1], z=p0[2], attitude=RP._wxyz(yaw * A0)), j, q[3:7])
        p, a = o.pose(j2, q2[3:7])
        self.assertLess(np.abs(p - p0 - yaw.apply(move)).max(), 1e-6)
        self.assertLess((RP._rot(a) * (yaw * turn * A0).inv()).magnitude(), 1e-9)
        self.assertLess(np.abs(o.base_shift(dict(path=dict(pelvis_pos=p0)), j2, q2[3:7])[:3] - yaw.apply(move)).max(), 1e-6)
        with self.assertRaisesRegex(ValueError, 'invalid'):
            o.anchor(dict(x=0., y=0., z=np.nan, attitude=[1., 0, 0, 0]), j, self.IMU)

    def test_plan_state(self):
        o = RP.StandOdometry(M, None); j = stand(); o.anchor(dict(x=-.5, y=0., z=.78, attitude=[1., 0, 0, 0]), j, self.IMU)
        s = RP.plan_state(M, dict(q=np.array([[0.] * 8, [.1] * 8])), o, j, self.IMU)
        self.assertEqual((len(s['posture']), set(s['posture']) & set(RP.PATH_JOINTS)), (35, set()))
        self.assertAlmostEqual(s['posture']['left_knee_joint'], .4)
        self.assertTrue(np.allclose(s['q_start'], .1) and np.allclose(s['pelvis_pos'], [-.5, 0., .78]))

    def test_feedforward_is_the_dynamics_of_the_model(self):
        """Against the bias torque of mj_forward plus a finite difference of the potential energy of the part."""
        r = np.random.default_rng(2); j, qd, w = stand(), r.normal(size=43) * .3, r.normal(size=3) * .1; imu = Rot.from_euler('xy', [3., -2.], degrees=True).as_quat()[[3, 0, 1, 2]]
        W = np.eye(4); W[:3, :3] = Rot.from_euler('xyz', [.3, .2, .1]).as_matrix(); W[:3, 3] = [.12, .01, -.03]
        d = mj.MjData(M); d.qpos[3:7] = imu; d.qpos[7:50] = j; d.qvel[3:6] = w; d.qvel[6:49] = qd; mj.mj_forward(M, d); dof = [M.joint(n).dofadr[0] for n in RP.PATH_JOINTS]

        def height(jj):
            d.qpos[7:50] = jj; mj.mj_kinematics(M, d); b = M.body(RP.WRIST).id
            return (d.xpos[b] + d.xmat[b].reshape(3, 3) @ (W[:3, :3] @ COM + W[:3, 3]))[2]
        want = d.qfrc_bias[dof].copy()
        for k, a in enumerate(AQ):
            up, dn = j.copy(), j.copy(); up[a] += 1e-5; dn[a] -= 1e-5
            want[k] += KG * RP.G * (height(up) - height(dn)) / 2e-5
        self.assertLess(np.abs(RP.ArmFeedforward(M, KG, COM)(j, qd, w, imu, W) - want).max(), 1e-6)

    def law(self):
        j = stand(); s1, path = short_paths(j[AQ]); L = RP.PathLaw(M, KG, COM, pelvis); return j, s1, path, L

    def built(self):
        j, s1, path, L = self.law(); b = L.build(s1, j, self.IMU, np.eye(4)); return j, s1, path, L, b, L.build_legs(b, path)

    def test_rest_rule(self):
        """Limits on both sides, window 0.3 s; one foot that moves alone is seen; noise of the encoders is averaged; a gap starts the window again."""
        j0, knees = stand(), [M.joint('%s_knee_joint' % s).qposadr[0] - 7 for s in ('left', 'right')]
        def run(v_arm=0., v_knee=0., knee=knees[0], gyro=0., n=400, noise=0., gap=None, bias=0.):
            s, r = RP.StandStill(M, np.radians([0., bias, 0.])), np.random.default_rng(1)
            for k in range(n):
                j = j0.copy(); j[AQ[0]] += v_arm * k * 1e-3; j[knee] += v_knee * k * 1e-3
                j[AQ] += r.normal(size=8) * noise
                if k != gap:
                    s.add(k * 1e-3, j, np.array([0., np.radians(gyro), 0.]))
            return s.measure()
        self.assertIsNone(run(n=299)); self.assertIsNotNone(run(n=300)); self.assertIsNone(run(gap=150)); self.assertIsNotNone(run(gap=99))
        r = run(); self.assertTrue(r['ok'] and max(r['wrist_mm_s']) < 1e-6)
        v = run(v_arm=1e-3)['wrist_mm_s']; self.assertLess(abs(v[0] - v[1]), 1e-6)      # an arm joint moves the wrist against both feet alike
        for f, ok in ((.98, True), (1.02, False)):
            self.assertEqual(run(v_arm=1e-3 * f * RP.REST_WRIST_MM_S / v[0])['ok'], ok)
            self.assertEqual(run(gyro=f * RP.REST_GYRO_DEG_S)['ok'], ok)
        self.assertTrue(run(gyro=.3, bias=.3)['ok'] and not run(gyro=0., bias=.3)['ok'])
        self.assertLess(max(run(noise=1e-4)['wrist_mm_s']), .06)                            # end minus start of the window gives .13 with these values
        for i, k in enumerate(knees):                                                        # one foot moves alone, left or right
            r = run(v_knee=.005, knee=k); self.assertTrue(not r['ok'] and r['wrist_mm_s'][i] > 1. and r['wrist_mm_s'][1 - i] < 1e-6)

    def test_tables_of_both_parts(self):
        j, s1, path, L, b, two = self.built(); one = b['table']
        self.assertEqual((b['move'], b['end'], len(one['t'])), ((0., 1.), 3., 31))
        self.assertEqual([tuple(np.round(two[k], 6)) for k in ('leg1', 'leg2')], [(.5, 1.1), (1.6, 2.4)])
        for t in (one, two['table']):
            self.assertEqual((float(t['att_weight']), bool(t['react']), float(t['ki_att'])), (0., True, 0.))
        for k in ('u0', 'Kp', 'M', 'V', 'RQ', 'legs', 'pel', 'arm_rows', 'wy_rows'):          # the waiting point is the same row in both tables
            self.assertLess(np.abs(one[k][-1] - two['table'][k][0]).max(), 1e-6 * max(1., np.abs(one[k][-1]).max()), k)
        with self.assertRaisesRegex(ValueError, 'starts .* mrad from the end'):
            L.build_legs(b, dict(path, q=path['q'] + 1e-3))
        with self.assertRaisesRegex(ValueError, 'stop_row'):
            L.build_legs(b, dict(path, go_row=10))
        with self.assertRaisesRegex(ValueError, '10 ms grid'):
            L.build_legs(b, dict(path, t=path['t'] * 1.01))
        with self.assertRaisesRegex(ValueError, '10 ms grid'):
            L.build(dict(s1, t=s1['t'] * 1.01), j, self.IMU, np.eye(4))

    def test_table_carries_the_part_where_it_is(self):
        """The centre of the part in the wrist frame, for a part pose that is turned: same table as for its centre given directly."""
        j, s1, path, L = self.law(); W = np.eye(4); W[:3, :3] = Rot.from_euler('xyz', [.9, -.6, 1.2]).as_matrix(); W[:3, 3] = [.12, .01, -.03]
        have = L.build(s1, j, self.IMU, W)['table']; c = W @ np.r_[COM, 1.]
        D = np.eye(4); D[:3, 3] = c[:3] - COM; same = L.build(s1, j, self.IMU, D)['table']; none = L.build(s1, j, self.IMU, np.eye(4))['table']
        self.assertLess(np.abs(have['u0'] - same['u0']).max(), 1e-9); self.assertGreater(np.abs(have['u0'] - none['u0']).max(), .02)

    def test_table_time(self):
        _, _, _, L = self.law(); L.one, L.legs, L.t_done = dict(move=(0., 1.), end=3.), dict(leg1=(.5, 1.1), leg2=(1.6, 2.4), end=5.4), None
        f = lambda *a: round(L.table_time(*a), 6)
        self.assertEqual([f(10. + c, 'stage1', min(c, 1.), 1.) for c in (0., .4, 1., 1.5, 3., 9.)], [0., .4, 1., 1.5, 3., 3.])      # runs on to the end of the standstill
        self.assertEqual([f(20. + c, 'leg1', min(c, .9), .9) for c in (0., .45, .9, 1.2, 5.)], [.5, .8, 1.1, 1.4, 1.55])            # a longer corrected leg on the nominal rows
        self.assertEqual([f(30. + c, 'leg1', x, .9) for c, x in ((0., .6), (1., .6), (2., .3), (3., 0.))], [.9, .9, .7, .5])        # stopped, then back
        self.assertEqual([f(40. + c, 'leg2', min(c, .8), .8) for c in (0., .8, 9.)], [1.6, 2.4, 5.4])

    def test_start_continues_the_last_torque_and_checks_the_stand(self):
        j, s1, path, L, b, two = self.built(); tb = b['table']
        s = (j, np.zeros(43), np.zeros(3), self.IMU); u = np.linspace(-5., 5., 12)
        L.start(5., s, u, b); self.assertTrue(np.allclose(L.torque(5., s, 'stage1', 0., 1.), u, atol=1e-12))
        for k in range(1, 1600):
            x = L.torque(5. + k * 1e-3, s, 'stage1', 0., 1.)
            if k == 1:
                self.assertLess(np.abs(x - u).max(), .05)
        self.assertLess(np.abs(x - tb['u0'][0]).max(), .02)                                 # after the blend: the table's own torque at rest
        def moved(name, by):
            x = j.copy(); x[M.joint(name).qposadr[0] - 7] += by; return (x,) + s[1:]
        for name in ('left_knee_joint', 'waist_yaw_joint', 'right_wrist_yaw_joint', 'left_hand_thumb_0_joint'):
            with self.assertRaisesRegex(RP.StandLost, 'joints differ'):
                L.start(5., moved(name, .006), u, b)
        for name in ('right_hand_thumb_0_joint', 'right_hand_index_1_joint', 'right_hand_middle_1_joint'):      # the grip follows the part that turns in the hand
            for by in (.012, -.049):
                L.start(5., moved(name, by), u, b); self.assertAlmostEqual(L.grip_moved, abs(by), places=9)
            for by in (.051, -.051, np.nan):
                law = L.law
                with self.assertRaisesRegex(RP.StandLost, 'fingers moved: part may have shifted or been lost'):
                    L.start(5., moved(name, by), u, b)
                self.assertIs(L.law, law)                                                    # the law was not started
        self.assertEqual(sorted(M.joint(int(k) + 1).name for k in L.grip), sorted(n for n in (M.joint(i).name for i in range(M.njnt)) if n.startswith('right_hand_')))
        tilt = Rot.from_euler('x', .3, degrees=True).as_quat()[[3, 0, 1, 2]]
        with self.assertRaisesRegex(RP.StandLost, 'attitude differs'):
            L.start(5., s[:3] + (tilt,), u, b)
        with self.assertRaisesRegex(ValueError, 'att_weight 400'):
            L.start(5., s, u, dict(b, table=dict(tb, att_weight=np.array(400.))))

    def test_change_of_the_table_at_the_waiting_point_has_no_step(self):
        """Arm on its rows, body still: through stage 1, the standstill, leg 1, its stop, leg 2. Largest change of the torque per tick; integral and
        anchor of the law are kept."""
        j, s1, path, L, b, two = self.built(); L.start(0., (j, np.zeros(43), np.zeros(3), self.IMU), np.zeros(12), b)

        def at(seg, c, length, rows, first, t):
            jj, r = j.copy(), np.zeros(43); jj[AQ] = [np.interp(c, np.arange(len(rows)) * .01, rows[:, k]) for k in range(8)]
            return L.torque(t, (jj, r, np.zeros(3), self.IMU), seg, c, length)
        q, out, t = path['q'], [], 0.
        for seg, rows, length, still in (('stage1', s1['q'], 1., 2.6), ('leg1', q[:61], .6, .5), ('leg2', q[110:], .8, .2)):
            if seg == 'leg1':
                with self.assertRaisesRegex(RuntimeError, 'missing at the start of leg 1'):
                    L.torque(t, (j, np.zeros(43), np.zeros(3), self.IMU), 'leg1', 0., .6)
                L.extend(two); before = (L.law.t0, L.law.I.copy(), L.law.ank0.copy())
            for k in range(int(round((length + still) * 1000))):
                out.append(at(seg, min(k * 1e-3, length), length, rows, 0, t)); t += 1e-3
                if seg == 'leg1' and k == 0:
                    self.assertLess(np.abs(out[-1] - out[-2]).max(), .05)                   # the tick of the change: half of the reaction, no more
                    for key in L.KEYS:                                                        # every array of the law is now that of the legs
                        self.assertTrue(np.array_equal(getattr(L.law, key), np.asarray(two['table'][key], float)), key)
                    self.assertTrue(L.part == 2 and L.law.t0 == before[0] and np.array_equal(L.law.ank0, before[2]) and np.abs(L.law.I - before[1]).max() < 1e-4)
        self.assertLess(np.abs(np.diff(np.array(out)[1600:], axis=0)).max(), .05)

    def test_whole_run_with_the_real_law(self):
        """Continuation, driver and the real path law in one run (planner and sensors are stubs, the arm follows exactly, the body stands still)."""
        from . import test_run_b_live as TL
        law = RP.PathLaw(M, KG, COM, pelvis); starts, start = [], law.start
        law.start = lambda t, s, u, b: (starts.append((t, u.copy())), start(t, s, u, b))
        qa, qb = TL.rows(TL.Q0 + .03, np.full(8, .02), .2, .5)[1], TL.rows(TL.Q0 + .05, np.full(8, .02), .2)[1]
        path = dict(t=np.arange(len(qa) + len(qb) - 1) * .01, q=np.vstack([qa, qb[1:]]), stop_row=20, go_row=len(qa) - 1)
        def asked(law):
            real, seen = law.leg_high, []; law.leg_high = lambda seg, length: seen.append((seg, round(length, 9), real(seg, length))) or seen[-1][2]; return seen
        seen = asked(law)
        with TL.Case().short():
            r = TL.Rig(law=law, posture=stand(), late='mark', change=dict(plan=dict(path=path))).run()                         # mark: the tables take longer than the short slots here
        self.assertEqual(seen, [('leg1', .2, ''), ('leg2', .5, '')])
        with mock.patch.object(RP, 'FORCES_MAX_NM', dict(stage1=50., legs=50.)), TL.Case().short():      # the same with the setting on; wide limits, because the ramps of this test are about seven times harder than a real path
            two = RP.PathLaw(M, KG, COM, pelvis, forces='all'); seen = asked(two); r2 = TL.Rig(law=two, posture=stand(), late='mark', change=dict(plan=dict(path=path))).run(); said = r2.live.summary()['leg_law']
        self.assertEqual((r2.states, seen, r2.live.fallback), (TL.DOWN, [('leg1', .2, ''), ('leg2', .5, '')], None), r2.c.reason); self.assertTrue(said['forces'] == 'all' and min(said['largest_nm'].values()) > 1e-4, said); self.assertIsNotNone(two.law.uv)
        with mock.patch.object(RP, 'FORCES_MAX_NM', dict(stage1=50., legs=1e-9)), TL.Case().short():      # only in stage 1: the limit of the legs is not asked, the law has zeros there
            one = RP.PathLaw(M, KG, COM, pelvis, forces='stage1'); r3 = TL.Rig(law=one, posture=stand(), late='mark', change=dict(plan=dict(path=path))).run(); said = r3.live.summary()['leg_law']
        self.assertEqual((r3.states, r3.live.fallback, said['forces'], said['largest_nm']['leg1'], said['largest_nm']['leg2']), (TL.DOWN, None, 'stage1', 0., 0.), r3.c.reason); self.assertGreater(said['largest_nm']['stage1'], 1e-4); self.assertEqual(float(np.abs(one.law.uv).max()), 0.)
        self.assertEqual(r.states, TL.DOWN, r.c.reason); self.assertEqual((len(starts), law.part), (1, 2)); self.assertIsNone(r.live.fallback)
        on = [o for o in r.out if o[1] is not None]; legs = np.array([o[1] for o in on]); i = next(k for k, o in enumerate(on) if o[0] >= starts[0][0] - 1e-9)
        self.assertLess(max(np.abs(legs[i] - starts[0][1]).max(), np.abs(legs[i] - legs[i - 1]).max()), 1e-12, 'the first torque is the last applied one')
        # The tables hold a 50 ms mean of the arm acceleration, so half of the reaction comes with the first row of a leg. The ramps of this test (.03 rad
        # in .2 s) are about seven times harder than a real path (.65 rad/s2 at the most). A jump of the table time must not be read as speed (would be 1.3).
        # Leg 2 of the stub lasts .5 s on .2 s of the table: its stretched time ends with a step, which a real path (nearly equal lengths) does not have.
        step = np.abs(np.diff(legs[i - 1:], axis=0)).max(axis=1); st = [o[3] for o in on[i - 1:]]
        first = [next(k for k, x in enumerate(st) if x == name) for name in ('entry', 'done')]
        near = np.array([min(abs(k - m) for m in first + [first[1] + 500]) <= 3 for k in range(len(step))])
        self.assertTrue(near.sum() < 25 and step.max() < .6 and step[~near].max() < .1, (step.max(), step[~near].max()))

    def test_left_arm_term_through_the_live_path(self):
        """Continuation, driver and the path law that the driver's own calculations build, with the switch TRIM_LEFT_ARM_TERM: 20 ms after the start of stage 1 the left arm goes 0.4 rad away from the pose of the table and stays there to the end. With the switch the legs get the torque for
        its weight from that tick on, in stage 1 and in both legs, and the log names the term; without it the program does not see the left arm, to the last bit. Before the movement both are the same.
        other speed: the plan plays leg 1 in 0.2 s and leg 2 in 0.5 s; in the table of this way they last 0.25 s and 0.4 s, so the table time runs 1.25 and 0.8 times as fast. The term is a weight: at the same place of the way it is the same, whatever the speed of the leg.
        All of it with TRIM_LEG_FORCES off and with all (wide limits: the ramps of this test are harder than a real path): the forces neither take the term away nor change it."""
        from . import test_run_b_live as TL
        qa, qb = TL.rows(TL.Q0 + .03, np.full(8, .02), .2, .5)[1], TL.rows(TL.Q0 + .05, np.full(8, .02), .2, .3)[1]      # the rows that the planner of TL plays
        path = dict(t=np.arange(len(qa) + len(qb) - 1) * .01, q=np.vstack([qa, qb[1:]]), stop_row=20, go_row=len(qa) - 1); arm = int(M.joint('left_shoulder_pitch_joint').qposadr[0]) - 7; plain, terms = path, {}
        sa, sb = TL.rows(TL.Q0 + .03, np.full(8, .02), .25, .5)[1], TL.rows(TL.Q0 + .05, np.full(8, .02), .16, .24)[1]; other = dict(t=np.arange(len(sa) + len(sb) - 1) * .01, q=np.vstack([sa, sb[1:]]), stop_row=25, go_row=len(sa) - 1)
        rates, real = [], AH.ArmTableLaw.step
        def step(law, *a, **k): u = real(law, *a, **k); rates.append(law._rate); return u
        for forces in ('off', 'all'):
            got = {}
            for way, path in (('as in the table', plain), ('other speed', other)):
                for on, move in (('0', 0.), ('0', -.4), ('1', 0.), ('1', -.4)):
                    rates.clear()
                    with mock.patch.object(RP, 'FORCES_MAX_NM', dict(stage1=50., legs=50.)), mock.patch.object(AH.ArmTableLaw, 'step', step), mock.patch.dict(os.environ, TRIM_LEFT_ARM_TERM=on), TL.Case().short():
                        r = TL.Rig(law=RP.PathLaw(M, KG, COM, pelvis, forces=forces), posture=stand(), late='mark', change=dict(plan=dict(path=path))); r.moved = {('stage1', .02): (arm, move)}; r.run()
                    self.assertEqual(r.states, TL.DOWN, r.c.reason); self.assertIsNone(r.live.fallback); said = r.live.summary()['leg_law']; self.assertEqual((said['left_arm_term'], said['forces']), (on == '1', forces))
                    self.assertEqual([p for p in ((r, len(list(g))) for r, g in itertools.groupby(round(float(x), 6) for x in rates)) if p[0] != 1.], [(1.25, 201), (.8, 501)] if way == 'other speed' else [])      # ticks of leg 1 and leg 2; standing, stage 1 and a leg as in the table: 1
                    got[on, move] = np.array([np.full(12, np.nan) if o[1] is None else o[1] for o in r.out]); t0 = next(e[0] for e in r.live.events if e[1] == 'stage1'); at = next(i for i, o in enumerate(r.out) if o[0] >= t0 + .02 - 1e-9)
                if way == 'as in the table': first, start = dict(got), at
            again, got, later, at = got, first, at, start; self.assertEqual(later, at); same = lambda a, b: np.array_equal(a, b, equal_nan=True); self.assertTrue(same(got['0', 0.], got['0', -.4])); self.assertTrue(same(got['1', 0.][:at], got['1', -.4][:at])); self.assertLess(np.nanmax(np.abs(got['1', 0.] - got['0', 0.])), 1e-6)
            term = np.abs(got['1', -.4] - got['0', -.4])[at:]; print('TRIM_LEG_FORCES=%s, ' % forces + 'left arm 0.4 rad off the pose of the table: leg torque other by %.2f to %.2f Nm' % (term.max(axis=1).min(), term.max())); self.assertGreater(term.max(axis=1).min(), .1); self.assertLess(term.max(), 20.)
            quick = np.abs(again['1', -.4] - again['0', -.4])[later:]; n = min(len(term), len(quick)); part = np.abs(quick[:n].max(axis=1) / term[:n].max(axis=1) - 1.).max(); print('the same with leg 1 at 1.25 and leg 2 at 0.8 of the speed of the table: other by %.2f %%' % (100 * part)); self.assertLess(part, .03); terms[forces] = term, quick, got['0', 0.]
        self.assertGreater(np.nanmax(np.abs(terms['all'][2] - terms['off'][2])), 1e-4); far = max(np.abs(a - b).max() for a, b in zip(terms['off'][:2], terms['all'][:2])); print('the term with the forces against without them, %d ticks: largest difference %.2g Nm, allowed 1e-9 Nm' % (len(terms['off'][0]), far)); self.assertLess(far, 1e-9)      # 1e-9: rounding of sums of torques of some 10 Nm

    def test_both_settings_through_the_live_path(self):
        """TRIM_LEG_FORCES together with TRIM_LEFT_ARM_TERM: continuation, driver and the path law that the driver's own calculations build, the left arm 0.4 rad off the pose of the table from 20 ms after the start of stage 1 to the end. With both settings the leg torque is
        that of neither plus what each of them adds alone, at every tick of the run: none switches the other off, none counts twice. The log names both. Each of them adds something in stage 1 and in the legs, stage1 has zeros in the law at the end."""
        from . import test_run_b_live as TL
        qa, qb = TL.rows(TL.Q0 + .03, np.full(8, .02), .2, .5)[1], TL.rows(TL.Q0 + .05, np.full(8, .02), .2, .3)[1]; path = dict(t=np.arange(len(qa) + len(qb) - 1) * .01, q=np.vstack([qa, qb[1:]]), stop_row=20, go_row=len(qa) - 1); arm = int(M.joint('left_shoulder_pitch_joint').qposadr[0]) - 7; got = {}
        for on in ('0', '1'):
            for word in RP.FORCES_IN:
                with self.subTest(left_arm=on, forces=word), mock.patch.object(RP, 'FORCES_MAX_NM', dict(stage1=50., legs=50.)), mock.patch.dict(os.environ, TRIM_LEFT_ARM_TERM=on), TL.Case().short():      # wide limits: the ramps of this test are harder than a real path
                    law = RP.PathLaw(M, KG, COM, pelvis, forces=word); r = TL.Rig(law=law, posture=stand(), late='mark', change=dict(plan=dict(path=path))); r.moved = {('stage1', .02): (arm, -.4)}; r.run(); said = r.live.summary()['leg_law']
                    self.assertEqual((r.states, r.live.fallback, said['left_arm_term'], said['forces']), (TL.DOWN, None, on == '1', word), r.c.reason); self.assertEqual(None if law.law.uv is None else bool(np.any(law.law.uv)), dict(off=None, stage1=False, all=True)[word])
                    got[on, word] = np.array([np.full(12, np.nan) if o[1] is None else o[1] for o in r.out]); at = [next(i for i, o in enumerate(r.out) if o[0] >= e[0] - 1e-9) for name in ('stage1', 'entry') for e in r.live.events if e[1] == name][:2]
        none, left = got['0', 'off'], got['1', 'off']; size = lambda x, part: float(np.nanmax(np.abs(x[part]))); parts = dict(stage1=slice(at[0], at[1]), legs=slice(at[1], None))
        for word in ('stage1', 'all'):
            both, forces = got['1', word], got['0', word]; self.assertTrue(np.array_equal(np.isnan(both), np.isnan(none))); far = np.nanmax(np.abs((both - none) - (left - none) - (forces - none))); rows = int((~np.isnan(both)).all(1).sum()); self.assertGreater(rows, 2000)
            print('TRIM_LEG_FORCES=%s and the left arm term: both together against the sum of what each adds alone, %d ticks: largest difference %.2g Nm, allowed 1e-9 Nm' % (word, rows, far)); self.assertLess(far, 1e-9)      # 1e-9: rounding of sums of torques of some 10 Nm
            print('TRIM_LEG_FORCES=%s, left arm 0.4 rad off:' % word, {k: 'forces %.4f, left arm term %.2f, both %.2f Nm' % (size(forces - none, p), size(left - none, p), size(both - none, p)) for k, p in parts.items()}); self.assertGreater(size(forces - none, parts['stage1']), 1e-4)
        for p in parts.values(): self.assertGreater(size(left - none, p), .1); self.assertGreater(size(got['0', 'all'] - none, p), 1e-4)

    @unittest.skipUnless(REF and BENCH, 'RUN_B_BENCH_REF / RUN_B_BENCH_PATH unset: bench proof not run')
    @mock.patch.dict(os.environ, TRIM_LEFT_ARM_TERM='0')
    def test_table_of_stage_1_and_first_torque_equal_the_bench(self):
        """Same inputs as the bench (scene model, start state, part centre; its record was made without the term for the left arm): every row of the bench table up to 11.5 s, that is stage 1 and the standstill
        after it, is bit-equal. With the term the first torque is the same, too, and the offset of the blend differs by 3e-11 Nm: the start posture is not exactly on its row (arm 3e-10 rad, waist yaw 3e-11 rad), and the term counts that difference. arm_rows, wy_rows, qdd: the time grid of the file has a rounding of 4e-15 s against row * 0.01."""
        B, P = np.load(REF, allow_pickle=True), np.load(BENCH); q = np.asarray(P['q'], float); self.assertEqual([str(n) for n in P['joint_names']], list(RP.PATH_JOINTS))
        m = mj.MjModel.from_xml_path(os.path.join(ROOT, 'g1_free.xml')); m.opt.impratio = 50; q0, v = B['q0'], B['v']; w = m.body(RP.WRIST).id; t = np.arange(957) * .01
        tb = AH.build_arm_table(m, q0, t, q[:957], list(RP.PATH_JOINTS), 0., 12., w, float(B['mp']), att_weight=RP.ATT_WEIGHT, react=RP.REACT, ki_att=RP.KI_ATT,
                                part_com=B['com_w'], pel_shift=np.zeros(3), shift_t=(0., 1.))
        L = RP.PathLaw(M, float(B['mp']), COM, lambda j, a: (q0[:3], a)); L.com = L.com * 0.; W = np.eye(4); W[:3, 3] = B['com_w']
        live = L.build(dict(t=t, q=q[:957]), q0[7:50], q0[3:7], W); self.assertEqual(live['end'], 12.)
        for k in RP.PathLaw.KEYS:
            n = 1151 if k.startswith('qdd') else 116; a, b = tb[k][:n], B['tab_' + k][:n]
            if k in ('arm_rows', 'wy_rows', 'qdd'):
                self.assertLess(np.abs(a - b).max(), 1e-11, k)
            else:
                self.assertTrue(np.array_equal(a, b), k)
            self.assertLess(np.abs(live['table'][k][:n] - b).max(), 1e-4, k)      # policy model instead of the scene
        law = AH.ArmTableLaw(m, tb, w, float(B['mp'])); law.start(0., q0[7:50], q0[3:7], u_prev=B['u_prev'], blend_s=RP.BLEND_S)
        self.assertTrue(np.array_equal(law.step(0., q0[7:50], v[6:49], q0[3:7], v[3:6], t_ref=0.), B['u']) and np.array_equal(law.blend_off, B['blend_off']))
        with mock.patch.dict(os.environ, TRIM_LEFT_ARM_TERM='1'): law = AH.ArmTableLaw(m, tb, w, float(B['mp']))
        law.start(0., q0[7:50], q0[3:7], u_prev=B['u_prev'], blend_s=RP.BLEND_S); self.assertTrue(law.left_on and np.array_equal(law.step(0., q0[7:50], v[6:49], q0[3:7], v[3:6], t_ref=0.), B['u'])); self.assertLess(np.abs(law.blend_off - B['blend_off']).max(), 1e-9)
        L.start(0., (q0[7:50], v[6:49], v[3:6], q0[3:7]), B['u_prev'], live); u = L.torque(0., (q0[7:50], v[6:49], v[3:6], q0[3:7]), 'stage1', 0., 9.56)
        self.assertTrue(np.abs(u - B['u']).max() < 1e-12 and np.abs(L.law.blend_off - B['blend_off']).max() < 1e-3)


@unittest.skipIf(M is None, 'TRIM_ROOT unset')
class Forces(unittest.TestCase):
    """TRIM_LEG_FORCES: velocity forces of the arm and inertia of the held part, given to the legs in advance (field uv). Everything else in the tables and, with off, every torque stays as it is. The made tables: off, on (all) and one (stage1)."""
    IMU, WP = np.array([1., 0., 0., 0.]), np.array([[1., 0., 0., .12], [0., 1., 0., .01], [0., 0., 1., -.03], [0., 0., 0., 1.]])
    NAMES = list(RP.PATH_JOINTS)

    @classmethod
    def setUpClass(cls):
        cls.off, cls.on, cls.one = cls.made('off'), cls.made('all'), cls.made('stage1')

    @classmethod
    def made(cls, forces, limits=None):
        with mock.patch.object(RP, 'FORCES_MAX_NM', limits or RP.FORCES_MAX_NM):
            j = stand(); s1, path = short_paths(j[AQ]); L = RP.PathLaw(M, KG, COM, pelvis, forces=forces); b = L.build(s1, j, cls.IMU, cls.WP); return j, s1, path, L, b, L.build_legs(b, path)

    def run_through(self, made, speed=1., rest=.2):
        """Every torque from the start of stage 1 to the end of leg 2, the arm on its rows, the body still. speed: of the table time in the moving parts."""
        j, s1, path, L, b, two = made; out, rate, t = [], [], 0.; q = path['q']; b = dict(b, law=copy.copy(b['law']))      # own law: at leg 1 the tables of the legs go into it, a real run starts it once
        L.start(0., (j, np.zeros(43), np.zeros(3), self.IMU), np.zeros(12), b); L.extend(two)
        for seg, rows, length, still in (('stage1', s1['q'], 1., 2.6), ('leg1', q[:61], .6, .5), ('leg2', q[110:], .8, rest)):
            for k in range(int(round((length / speed + still) * 1000))):
                c = min(k * 1e-3, length / speed); jj = j.copy(); jj[AQ] = [np.interp(c * speed, np.arange(len(rows)) * .01, rows[:, i]) for i in range(8)]
                out.append(L.torque(t, (jj, np.zeros(43), np.zeros(3), self.IMU), seg, c, length / speed)); rate.append((seg, L.law._last_ref[1] - L.law.t0, L.law._rate)); t += 1e-3
        return np.array(out), rate

    def both(self, a, b, share=None):
        """Two laws side by side, tick by tick with the same input: stage 1, leg 1, leg 2 and 3.5 s of standing. a, b: (joints, stage 1, path, law, job 1, job 2) as made() gives them. Torques of both; share(leg 2 clock): weight of a, for the torque of a hand-over from one to the other."""
        j, s1, path = a[:3]; q, out, mixed, t = path['q'], [], [], 0.
        for x in (a, b): x[3].start(0., (j, np.zeros(43), np.zeros(3), self.IMU), np.zeros(12), dict(x[4], law=copy.copy(x[4]['law']))); x[3].extend(x[5])
        for seg, rows, length, still in (('stage1', s1['q'], 1., 2.6), ('leg1', q[:61], .6, .5), ('leg2', q[110:], .8, 3.5)):
            for k in range(int(round((length + still) * 1000))):
                c = min(k * 1e-3, length); jj = j.copy(); jj[AQ] = [np.interp(c, np.arange(len(rows)) * .01, rows[:, i]) for i in range(8)]; s = (jj, np.zeros(43), np.zeros(3), self.IMU)
                ua, ub = (np.array(x[3].torque(t, s, seg, c, length)) for x in (a, b)); w = 1. if seg != 'leg2' or share is None else share(k * 1e-3); out.append((ua, ub)); mixed.append((seg == 'leg2' and k * 1e-3 >= length, w, *(w * ua + (1. - w) * ub))); t += 1e-3
        return np.array(out), np.array(mixed)

    def test_law_without_a_part_beside_the_law_with_it(self):
        """The law for the open hand (mass 0) has no forces of the planned movement, whatever the setting says, and says so; the law with the part keeps them, whichever is built first. Side by side each gives, to the last bit, what it gives alone. The hand-over from one to the other goes both ways while
        the arm stands behind the end of the path: there it costs nothing to have the forces in one law only, the torque of the hand-over is the same as with the setting off. In the middle of the path it is not: the law without a part belongs to the standing arm."""
        def law(kg, word): j = stand(); s1, path = short_paths(j[AQ]); L = RP.PathLaw(M, kg, COM, pelvis, forces=word); b = L.build(s1, j, self.IMU, self.WP); return j, s1, path, L, b, L.build_legs(b, path)
        for word in RP.FORCES_IN:
            with self.subTest(word): L = RP.PathLaw(M, 0., COM, pelvis, forces=word); r = L.record(); self.assertEqual((r['forces'], r['reason'], L.forces_in), ('off', 'no part', ())); self.assertNotIn('reason', RP.PathLaw(M, KG, COM, pelvis, forces=word).record())
        for kg in (-.1, np.nan, np.inf):
            with self.subTest(kg), self.assertRaisesRegex(ValueError, 'mass of the held part'): RP.PathLaw(M, kg, COM, pelvis)
        with self.assertRaisesRegex(ValueError, 'TRIM_LEG_FORCES must be off, stage1 or all'): RP.PathLaw(M, 0., COM, pelvis, forces='yes')
        first, empty, last, plain = law(KG, 'all'), law(0., 'all'), law(KG, 'all'), law(KG, 'off')
        for x in (first, last): self.assertEqual((x[3].forces, x[3].forces_in), ('all', ('stage1', 'legs'))); [self.assertTrue(np.array_equal(x[n]['table'][k], self.on[n]['table'][k]), (n, k)) for n in (4, 5) for k in x[n]['table']]
        self.assertEqual([(bool(empty[n]['table']['forces']), 'uv' in empty[n]['table']) for n in (4, 5)], [(False, False)] * 2)
        share = lambda c: float(np.interp(c, [1., 2., 2.5, 3.5], [1., 0., 0., 1.]))      # leg 2 ends at .8 s: with the part, without it, and back
        alone = [self.run_through(x, rest=3.5)[0] for x in (first, empty)]; two, u = self.both(first, empty, share); back, _ = self.both(empty, last); without, off = self.both(plain, empty, share)
        self.assertTrue(np.array_equal(two[:, 0], alone[0]) and np.array_equal(two[:, 1], alone[1]) and np.array_equal(back[:, 0], alone[1]) and np.array_equal(back[:, 1], alone[0])); self.assertIsNone(empty[3].law.uv); self.assertGreater(np.abs(first[3].law.uv).max(), 1e-4)
        self.assertEqual((u[:, 1].min(), u[-1, 1] > .99, bool(u[u[:, 1] < 1., 0].all())), (0., True, True)); there = u[:, 1] < 1.; cost = np.abs(u - off)[there, 2:].max(); path = np.abs(two[:, 0] - without[:, 0]).max(); weight = np.abs(two[:, 0] - two[:, 1])[there].max()
        print('hand-over to the law without a part and back, arm at rest, %d ticks: leg torque with the forces in one law other by %.2g Nm than with the setting off; on the path the forces are up to %.4f Nm, the weight of the part %.4f Nm' % (there.sum(), cost, path, weight))
        self.assertLess(cost, 1e-9); self.assertGreater(path, 1e-4); want = np.abs(first[5]['table']['u0'][-1] - empty[5]['table']['u0'][-1]).max(); print('the same from the two tables: %.4f Nm' % want); self.assertLess(abs(weight / want - 1.), .1)      # the two laws differ by the weight of the part, 1.3 N, as their tables say

    def test_only_the_new_field_differs(self):
        for part in (4, 5):
            a, b = self.off[part]['table'], self.on[part]['table']; self.assertEqual((set(b) - set(a), set(a) - set(b)), ({'uv'}, set())); self.assertEqual((bool(a['forces']), bool(b['forces'])), (False, True))
            for k in a:
                if k != 'forces': self.assertTrue(np.array_equal(a[k], b[k]), k)
            self.assertEqual(b['uv'].shape, (len(b['t']), 12)); self.assertGreater(np.abs(b['uv']).max(), 1e-4)
            print('largest torque of the two forces, table of %s: %.4f Nm' % ({4: 'stage 1', 5: 'the legs'}[part], np.abs(b['uv']).max()))
        for part, rest in ((4, 1.1), (5, 2.5)): t = self.on[part]['table']; self.assertLess(np.abs(t['uv'][t['t'] > rest]).max(), 1e-9)      # the path has ended: nothing

    def test_torque_is_that_of_today_plus_the_field(self):
        """Whole way, tick by tick: the difference to the law of today is the field at the table time, times the square of the rate, less its first value while the smooth start of the law lasts, nothing else; at half speed a quarter; while the table time rests nothing."""
        for speed, brake_s in ((1., None), (.5, None), (1., .05), (.5, .05)):                                                              # with the braking time of a stop, too: without a stop it changes nothing
            self.on[3].brake_s = brake_s; self.addCleanup(setattr, self.on[3], 'brake_s', None); a, _ = self.run_through(self.off, speed); b, at = self.run_through(self.on, speed); want = np.zeros_like(b)
            for i, (seg, s, rate) in enumerate(at): tb = self.on[4 if seg == 'stage1' else 5]['table']; want[i] = [np.interp(s, tb['t'], tb['uv'][:, k]) * rate ** 2 for k in range(12)]
            self.assertTrue(np.array_equal(a[0], b[0])); want = want - want[0] * np.clip(1. - np.arange(len(want))[:, None] * 1e-3 / RP.BLEND_S, 0., 1.)      # the law starts with the last applied torque; what the field has at time zero leaves over BLEND_S
            self.assertLess(np.abs(b - a - want).max(), 1e-12); self.assertGreater(np.abs(want).max(), 1e-4 * speed ** 2)
            moving = np.array([seg == 'stage1' and .3 < s < .7 for seg, s, r in at]); self.assertTrue(np.allclose([r for (_, _, r), m in zip(at, moving) if m], speed, atol=1e-6))
            self.assertLess(np.abs(np.diff(b, axis=0)).max(), np.abs(np.diff(a, axis=0)).max() + .01)                                            # no larger step per tick than today
        for law in (self.off, self.on): self.assertTrue(law[3].part == 2)
        still = self.on[3]
        with mock.patch.object(still.law, '_uv_rate', 1.): self.assertGreater(np.abs(still.law._ref(.6)[0]['u0'] - self.at_rest(still.law, .6)).max(), 1e-5)      # at 0.6 s of this table the field is there
        with mock.patch.object(still.law, '_uv_rate', 0.): self.assertTrue(np.array_equal(still.law._ref(.6)[0]['u0'], self.at_rest(still.law, .6)))

    def test_only_in_stage_1(self):
        """stage1: in stage 1 every torque is that of all, in both legs that of off, bit for bit, whatever the speed; the table of the legs is the one of off, entry by entry. The field of stage 1 does not stay in the law."""
        a, b, c = self.off[5]['table'], self.one[5]['table'], self.one[4]['table']; self.assertEqual(set(a), set(b)); self.assertTrue(all(np.array_equal(a[k], b[k]) for k in a)); self.assertEqual(set(c), set(self.on[4]['table'])); self.assertTrue(all(np.array_equal(c[k], self.on[4]['table'][k]) for k in c))
        for speed in (1., .5, 1.25):
            with self.subTest(speed):
                off, _ = self.run_through(self.off, speed); on, at = self.run_through(self.on, speed); one, _ = self.run_through(self.one, speed); first = np.array([x[0] == 'stage1' for x in at]); self.assertGreater(int(first.sum()), 1.5e3); self.assertGreater(int((~first).sum()), 1e3)      # the smooth start (1.5 s) is over before leg 1
                self.assertTrue(np.array_equal(one[first], on[first])); self.assertTrue(np.array_equal(one[~first], off[~first])); self.assertGreater(np.abs(one[first] - off[first]).max(), 1e-4 * speed ** 2); self.assertGreater(np.abs(on[~first] - off[~first]).max(), 1e-5)
                self.assertEqual((self.one[3].law.uv.shape, float(np.abs(self.one[3].law.uv).max())), ((len(b['t']), 12), 0.))
        self.assertEqual(self.one[3].leg_high('leg1', 1e-3), ''); self.made('stage1', dict(stage1=.35, legs=1e-9))      # nothing in the legs that a limit could count for
        with self.assertRaisesRegex(RP.RuleRefusal, 'limit'): self.made('stage1', dict(stage1=1e-9, legs=.11))

    def test_words_of_the_setting(self):
        for env, want in (({}, 'off'), (dict(TRIM_LEG_FORCES='off'), 'off'), (dict(TRIM_LEG_FORCES='stage1'), 'stage1'), (dict(TRIM_LEG_FORCES='all'), 'all')): self.assertEqual(RP.forces_setting(env), want)
        for word in ('', ' ', 'Stage1', ' stage1', 'stage1 ', 'stage 1', 'legs', 'on', '1', '0', 'none', 'OFF', 'stage1,legs'):
            with self.subTest(word), self.assertRaisesRegex(ValueError, 'TRIM_LEG_FORCES must be off, stage1 or all'): RP.forces_setting(dict(TRIM_LEG_FORCES=word))
            with self.subTest(law=word), self.assertRaisesRegex(ValueError, 'must be off, stage1 or all'): RP.PathLaw(M, KG, COM, pelvis, forces=word)
        for word in (None, True, False):
            with self.subTest(law=word), self.assertRaisesRegex(ValueError, 'must be off, stage1 or all'): RP.PathLaw(M, KG, COM, pelvis, forces=word)
        self.assertEqual(RP.PathLaw(M, KG, COM, pelvis).forces, 'off')

    # largest torque [Nm] of these forces in the two paths of f1 and S13 v6: the limits FORCES_MAX_NM are 1.7 times these values. At the limits themselves the step on a stop is 1.7 times as large, in stage 1 then .014 Nm per tick
    KNOWN = dict(stage1=RP.FORCES_MAX_NM['stage1'] / 1.7, leg1=RP.FORCES_MAX_NM['legs'] / 1.7, leg2=RP.FORCES_MAX_NM['legs'] / 1.7)

    def stopped(self, forces, at, brake_s, back=False):
        """The real track and the leg law, the arm on its target: stop at (segment, time in it), then .3 s more (back: .6 s, with the way back). Both tables with the field scaled to the size of the known paths (KNOWN). Returns the torques, table time, segment and mode per tick, and the tick of the stop. The law starts with the last applied torque, so what the field has at time zero is missing and comes over BLEND_S (test above); it is added to the torques here."""
        from . import run_b_live as RL
        j, s1, path, _, b, two = dict(off=self.off, all=self.on, stage1=self.one)[forces]; q = path['q']; L = RP.PathLaw(M, KG, COM, pelvis, brake_s=brake_s, forces=forces); law = copy.copy(b['law']); b, two = dict(b, law=law), dict(two)
        if forces != 'off': law.uv = law.uv * self.KNOWN['stage1'] / np.abs(law.uv).max()
        if forces == 'all':
            tb = two['table'] = dict(two['table']); uv, t = np.array(tb['uv']), tb['t']
            for leg in ('leg1', 'leg2'): rows = (t > two[leg][0] - .06) & (t < two[leg][1] + .06); uv[rows] *= self.KNOWN[leg] / np.abs(uv[rows]).max()
            tb['uv'] = uv
        first = np.array(law.uv[0]) if forces != 'off' else np.zeros(12); out, seen, t, stop = [], [], 0., None; track = RL.Track(s1['q'][0])
        L.start(0., (j, np.zeros(43), np.zeros(3), self.IMU), np.zeros(12), b); L.extend(two)
        for seg, rows, length, still in (('stage1', s1['q'], 1., .1), ('leg1', q[:61], .6, .1), ('leg2', q[110:], .8, .1)):
            track.play(t, np.arange(len(rows)) * .01, rows, seg); n = int(round((length + still) * 1000))
            k = -1
            while (k := k + 1) < n or stop is not None:      # after a stop the segment goes on until the .3 or .6 s are over
                if (seg, k) == at: stop = len(out); track.back(t) if back else track.stop(t)
                if stop is not None and len(out) > stop + (600 if back else 300): return np.array(out) + first * np.clip(1. - np.arange(len(out))[:, None] * 1e-3 / RP.BLEND_S, 0., 1.), seen, stop
                qq, _ = track.update(t); jj = j.copy(); jj[AQ] = qq; out.append(L.torque(t, (jj, np.zeros(43), np.zeros(3), self.IMU), track.seg, track.clock, track.length)); seen.append((seg, L.law._last_ref[1] - L.law.t0, track.mode)); t += 1e-3

    def test_stop_in_every_segment(self):
        """A stop in the middle of each moving part: what the setting adds is the field at the place of the stop times the square of the speed that the braking arm still has, tick by tick, and nothing after the braking. No torque step is more than .01 Nm larger than with
        the setting off (as in a run without a stop). Control, once in each part: without the braking time the whole field vanishes in one tick, and that is more."""
        from . import run_b_live as RL
        T = int(round(RL.STOP_RAMP_S * 1000)); tables = dict(stage1=self.on[4]['table'], leg1=self.on[5]['table'], leg2=self.on[5]['table']); most = {}
        for seg, k in (('stage1', 500), ('stage1', 750), ('leg1', 180), ('leg1', 430), ('leg2', 400), ('leg2', 610)):
            with self.subTest(seg, tick=k):
                a, _, n = self.stopped('off', (seg, k), RL.STOP_RAMP_S); b, at, m = self.stopped('all', (seg, k), RL.STOP_RAMP_S); self.assertEqual((n, len(a)), (m, len(b))); add = b - a; step = lambda x: float(np.abs(np.diff(x[n - 60:], axis=0)).max())
                self.assertEqual({x[1] for x in at[n:]}, {at[n - 1][1]}); self.assertEqual([x[2] for x in at[n:n + T + 1]], ['ramp'] * (T - 1) + ['hold'] * 2)      # the table time rests from the tick of the stop on, the arm T ticks later
                left = np.clip(1. - (np.arange(len(add) - n) + 1.) / T, 0., 1.)[:, None] ** 2; self.assertGreater(np.abs(add[n - 1]).max(), .3 * self.KNOWN[seg])
                self.assertLess(np.abs(add[n:] - left * add[n - 1]).max(), 1e-9); self.assertLess(step(b), step(a) + .01); most[seg, k] = step(add)
                if k not in (500, 180, 400): continue
                one, _, _ = self.stopped('stage1', (seg, k), RL.STOP_RAMP_S); in_leg = np.array([x[0] != 'stage1' for x in at]) & (np.arange(len(at)) >= 1100)      # only in stage 1: a stop there is that of all, bit for bit; in a leg nothing is added, before the stop and after it (1e-12: what the smooth start still has of the first value is put back above)
                self.assertTrue(np.array_equal(one[:1100], b[:1100])); self.assertLess(np.abs((one - a)[in_leg]).max(initial=0.), 1e-12); self.assertEqual(bool(in_leg.any()), seg != 'stage1')
                c, _, _ = self.stopped('all', (seg, k), None); self.assertAlmostEqual(float(np.abs((c - a)[n] - (c - a)[n - 1]).max()), float(np.abs(add[n - 1]).max()), delta=1e-9); self.assertGreater(step(c - a), 8. * step(add))
        print('largest step per tick of what the setting adds, stop in each part [Nm]:', {'%s %d' % k: round(v, 4) for k, v in most.items()})
        for k in (300, 620):                                                                       # a way back from the movement: after the braking nothing is added. One from rest while the table time still runs: it runs in the tick of the way back, too, and from the next one on nothing is added; that one step is small
            with self.subTest('back', tick=k): a, _, n = self.stopped('off', ('leg1', k), RL.STOP_RAMP_S, back=True); b, at, _ = self.stopped('all', ('leg1', k), RL.STOP_RAMP_S, back=True); self.assertIn('back', {x[2] for x in at}); add = b - a; self.assertLess(np.abs(add[n + (T if k == 300 else 1):]).max(), 1e-12); self.assertLess(np.abs(np.diff(add[n - 60:], axis=0)).max(), .01)

    def test_turned_grip_pose(self):
        """The centre of the part is given in the part and turned with the grip pose. A pose that is turned, and a centre that is turned instead, are the same grip: the same tables, with the forces and the weight. Without the turn both are others."""
        R = Rot.from_euler('xyz', (40., -65., 110.), degrees=True).as_matrix(); turned = self.WP.copy(); turned[:3, :3] = R; j = stand(); s1, path = short_paths(j[AQ]); made = []
        for W, com in ((turned, COM), (self.WP, R @ COM), (self.WP, COM)): L = RP.PathLaw(M, KG, com, pelvis, forces='all'); b = L.build(s1, j, self.IMU, W); made.append((b['table'], L.build_legs(b, path)['table']))
        for part in (0, 1):
            for key in ('uv', 'u0'): a, same, other = (x[part][key] for x in made); self.assertLess(np.abs(a - same).max(), 1e-10); self.assertGreater(np.abs(a - other).max(), 1e-5 if key == 'uv' else 1e-3)

    def test_leg_shorter_than_planned(self):
        """The largest torque that the law adds in a leg that is played faster than planned is the one that leg_high looks at; just within the limit the leg may start, just above it is named, for each leg by itself. With the setting off nothing is asked."""
        a, _ = self.run_through(self.off, 1.25); b, at = self.run_through(self.on, 1.25); L, tb = self.on[3], self.on[5]['table']; seg = np.array([x[0] for x in at]); most = {}
        for leg in ('leg1', 'leg2'):
            t0, t1 = self.on[5][leg]; used = [k for k in range(len(tb['t']) - 1) if tb['t'][k + 1] > t0 + 1e-9 and tb['t'][k] < t1 - 1e-9]; most[leg] = float(np.abs(tb['uv'][used[0]:used[-1] + 2]).max()); added = float(np.abs(b - a)[seg == leg].max())
            self.assertAlmostEqual(added / (most[leg] * 1.25 ** 2), 1., delta=.01)                      # what the law really adds, to 1 % (its ticks do not meet every row)
            for limit in (most[leg], 1.7 * most[leg], .11):
                with mock.patch.object(RP, 'FORCES_MAX_NM', dict(stage1=0., legs=limit)):
                    short = (t1 - t0) * np.sqrt(most[leg] / limit); self.assertEqual((L.leg_high(leg, short * (1 + 1e-9)), L.leg_high(leg, 3 * short)), ('', ''))
                    self.assertRegex(L.leg_high(leg, short * (1 - 1e-9)), '%s lasts .* leg torque .* limit' % leg)
            with mock.patch.object(RP, 'FORCES_MAX_NM', dict(stage1=1., legs=np.nan)): self.assertTrue(L.leg_high(leg, t1 - t0))
            self.assertEqual((self.off[3].leg_high(leg, 1e-3), self.one[3].leg_high(leg, 1e-3)), ('', '')); self.assertTrue(L.leg_high(leg, 1e-3))
        with mock.patch.object(RP, 'FORCES_MAX_NM', dict(stage1=1., legs=1.)):      # a leg that begins and ends between two rows: both outer rows count
            uv = np.zeros((6, 12)); fake = RP.PathLaw(M, KG, COM, pelvis, forces='all'); fake.legs = dict(leg1=(.12, .28), table=dict(t=np.arange(6) * .1, uv=uv))
            for k in range(6): uv[:] = 0.; uv[k, 3] = -2.; self.assertEqual(bool(fake.leg_high('leg1', .16)), k in (1, 2, 3), k)
            fake.legs['leg1'] = (.13, .17); uv[:] = 0.; uv[2, 0] = 2.; self.assertTrue(fake.leg_high('leg1', .04)); uv[:] = 0.; uv[3, 0] = 2.; self.assertEqual(fake.leg_high('leg1', .04), '')
        self.assertNotAlmostEqual(most['leg1'], most['leg2'], places=4); print('largest torque of the two forces: leg 1 %.4f, leg 2 %.4f Nm' % (most['leg1'], most['leg2']))

    def test_acceleration_that_the_planner_side_looks_at(self):
        """run_b_planner.legs_of looks at the acceleration that the law really has in its table, leg by leg."""
        from . import run_b_planner as RPL
        path, two = self.off[2], self.off[5]; tb = two['table']; got = RPL.legs_of(path, .01)
        for leg in (1, 2):
            a, b = two['leg%d' % leg]; rows = (tb['qdd_t'] > a - 1e-9) & (tb['qdd_t'] < b + 1e-9); self.assertAlmostEqual(got[leg][0], b - a, places=9); self.assertAlmostEqual(got[leg][1], float(np.abs(tb['qdd'][rows]).max()), places=9)

    @staticmethod
    def at_rest(law, s):
        uv, law.uv = law.uv, None
        try: return law._ref(s)[0]['u0']
        finally: law.uv = uv

    def test_left_arm_term_in_the_record_is_that_of_the_law(self):
        """Not the setting of the process: what the law object does. None as long as no law has started."""
        for on in (True, False):
            law = copy.copy(self.off[4]['law']); law.left_on = on; L = RP.PathLaw(M, KG, COM, pelvis); self.assertIsNone(L.record()['left_arm_term'])
            L.start(0., (self.off[0], np.zeros(43), np.zeros(3), self.IMU), np.zeros(12), dict(self.off[4], law=law)); self.assertIs(L.record()['left_arm_term'], on)

    def test_field_is_that_of_the_table_in_use(self):
        """At the change to the table of the legs the field changes with it; the old one would be another. With the setting off the law has none, in both parts."""
        self.run_through(self.on); L, one, two = self.on[3], self.on[4]['table'], self.on[5]['table']; self.assertTrue(np.array_equal(L.law.uv, two['uv'])); self.assertFalse(np.array_equal(one['uv'][:len(two['uv'])], two['uv'][:len(one['uv'])]))
        self.assertNotIn('uv', L.KEYS); self.run_through(self.off); self.assertIsNone(self.off[3].law.uv)
        none = dict(stage1=None, leg1=None, leg2=None); row = two['t']; of = lambda leg: float(np.abs(two['uv'][(row > self.on[5][leg][0] - .1 + 1e-9) & (row < self.on[5][leg][1] + .1 - 1e-9)]).max())      # rows 0.1 s apart: from the last one before the leg to the first one behind it
        self.assertEqual(L.record(), dict(left_arm_term=AH.left_arm_setting(os.environ), forces='all', largest_nm=dict(stage1=float(np.abs(one['uv']).max()), leg1=of('leg1'), leg2=of('leg2')))); self.assertNotEqual(of('leg1'), of('leg2')); self.assertEqual(self.off[3].record(), dict(left_arm_term=AH.left_arm_setting(os.environ), forces='off', largest_nm=none))
        self.run_through(self.one); self.assertEqual(self.one[3].record()['forces'], 'stage1'); self.assertEqual(self.one[3].record()['largest_nm'], dict(stage1=float(np.abs(one['uv']).max()), leg1=0., leg2=0.))
        # the table of the legs is there, but leg 1 has not begun: only the first one was used
        L = RP.PathLaw(M, KG, COM, pelvis, forces='all'); self.assertEqual(L.record()['largest_nm'], none); L.start(0., (self.on[0], np.zeros(43), np.zeros(3), self.IMU), np.zeros(12), dict(self.on[4], law=copy.copy(self.on[4]['law']))); L.extend(self.on[5]); self.assertEqual(L.record()['largest_nm'], dict(none, stage1=float(np.abs(one['uv']).max())))

    def test_forces_against_the_inverse_dynamics(self):
        """Own calculation: the part as a point mass inside a second model, exact speeds and accelerations of the ramp, inverse dynamics of the whole robot, minus the weight at rest, minus mass x acceleration of the arm (which the table has already).
        planned_forces with rows of the unit matrix as map gives the 18 forces themselves. With the other sign the difference is far above the limit."""
        j = stand(); q, dq, T = j[AQ], np.array([.5, -.4, .3, .6, .4, -.3, .2, .3]), 1.; t, rows = ramp(q, dq, T); com = self.WP[:3, 3] + COM; w = M.body(RP.WRIST).id; q0 = np.zeros(M.nq); q0[:3], q0[3:7] = pelvis(j, self.IMU); q0[7:50] = j
        dofs = np.r_[0:6, [M.joint(n).dofadr[0] for n in RP.LEG_NAMES]]; da = [M.joint(n).dofadr[0] for n in self.NAMES]; grid = np.arange(11) * .1; at = lambda s: np.array([np.interp(np.clip(s, 0., t[-1]), t, c) for c in rows.T]).T; parts = []
        for first in (0, 6): E = np.zeros((11, 12, 18)); E[:, range(12), range(first, first + 12)] = 1.; parts.append(AH.planned_forces(M, q0, at, grid, E, dofs, self.NAMES, w, KG, com, 1e3))
        have = np.hstack([parts[0], parts[1][:, 6:]]); two = mj.MjModel.from_xml_path(os.path.join(ROOT, 'approach.xml')); m0, c0 = float(two.body_mass[w]), two.body_ipos[w].copy(); R = np.zeros(9); mj.mju_quat2Mat(R, two.body_iquat[w]); R = R.reshape(3, 3)
        I = R @ np.diag(two.body_inertia[w]) @ R.T; c = (m0 * c0 + KG * com) / (m0 + KG); D = lambda r: float(r @ r) * np.eye(3) - np.outer(r, r); I = I + m0 * D(c0 - c) + KG * D(com - c); lam, V = np.linalg.eigh(I); V[:, 0] *= np.linalg.det(V)
        two.body_mass[w], two.body_ipos[w], two.body_inertia[w] = m0 + KG, c, lam; quat = np.zeros(4); mj.mju_mat2Quat(quat, V.ravel()); two.body_iquat[w] = quat; d1, d2 = mj.MjData(M), mj.MjData(two); diff = np.zeros((2, len(grid), 18))

        def force(m, d, qq, vv, aa):
            d.qpos[:] = q0; d.qpos[7 + AQ] = qq; d.qvel[:] = 0.; d.qvel[da] = vv; mj.mj_kinematics(m, d); mj.mj_comPos(m, d); mj.mj_crb(m, d); mj.mj_comVel(m, d); d.qacc[:] = 0.; d.qacc[da] = aa; out = np.zeros(m.nv); mj.mj_rne(m, d, 1, out); return out[dofs]
        for k, s in enumerate(grid):
            u = s / T; w_, v_, a_ = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5, (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4) / T, (60 * u - 180 * u ** 2 + 120 * u ** 3) / T ** 2; qq, vv, aa = q + w_ * dq, v_ * dq, a_ * dq; zero = np.zeros(8)
            want = force(two, d2, qq, vv, aa) - force(two, d2, qq, zero, zero) - (force(M, d1, qq, zero, aa) - force(M, d1, qq, zero, zero))
            for i, sign in enumerate((1., -1.)): diff[i, k] = np.abs(have[k] - sign * want)
        moments, inside, ends = float(diff[0, :, 3:].max()), float(diff[0, 1:-1, :3].max()), float(diff[0, [0, -1], :3].max())      # the first and the last row: the 50 ms mean of the acceleration reaches over the end of the movement there
        print('18 forces against the inverse dynamics: moments at most %.4f Nm, forces %.4f N, in the first and last row %.4f N; with the other sign %.4f, largest force %.4f' % (moments, inside, ends, diff[1].max(), np.abs(have).max()))
        self.assertLess(moments, .01); self.assertLess(inside, .005); self.assertLess(ends, .02); self.assertGreater(diff[1].max(), .1)

    def test_what_is_refused_when_a_table_is_made(self):
        j, s1, path = self.on[:3]; w = M.body(RP.WRIST).id; q0 = self.on[4]['table']['q0']; com = self.WP[:3, 3] + COM
        def table(names=self.NAMES, kg=KG, com=com, most=.35, **k): return AH.build_arm_table(M, q0, s1['t'], s1['q'], names, 0., 1.5, w, kg, att_weight=0., part_com=com, forces=True, forces_max_nm=most, **k)
        for words, k in (('body shift', dict(pel_shift=(.001, 0., 0.))), ('another order', dict(names=self.NAMES[::-1])), ('need the held part', dict(kg=0.)), ('need the held part', dict(com=None)), ('no limit named', dict(most=None)), ('no limit named', dict(most=np.nan)), ('no limit named', dict(most=0.))):
            with self.subTest(words, k=str(k)[:40]), self.assertRaisesRegex(ValueError, words): table(**k)
        for part, which, start in ((4, 'stage1', 'stage 1'), (5, 'legs', 'the legs')):
            tb, most = self.on[part]['table'], float(np.abs(self.on[part]['table']['uv']).max())
            for f, ok in ((1 + 1e-9, True), (1 - 1e-9, False)):                                                          # just below and just above the limit of this table; the other table keeps its own
                limits = {'stage1': .35, 'legs': .11, which: most * f}
                with self.subTest(which, ok=ok):
                    if ok: self.made('all', limits)
                    else:
                        with self.assertRaisesRegex(RP.RuleRefusal, r'leg torque .* limit') as e: self.made('all', limits)      # a named limit, no error of the program
                        self.assertTrue(is_rule(e.exception))
        at = lambda s: np.array([np.interp(np.clip(s, 0., s1['t'][-1]), s1['t'], c) for c in s1['q'].T]).T; tb = self.on[4]['table']; dofs = np.r_[0:6, [M.joint(n).dofadr[0] for n in RP.LEG_NAMES]]
        go = lambda Mm, most: AH.planned_forces(M, q0, at, tb['t'], Mm, dofs, self.NAMES, w, KG, com, most); most = np.abs(tb['uv']).max(); self.assertTrue(np.array_equal(go(tb['M'], .35), tb['uv']))
        for sign in (1., -1.):                                                                                          # both signs
            go(sign * tb['M'], most * (1 + 1e-9))
            with self.assertRaisesRegex(AH.ForceLimit, 'limit'): go(sign * tb['M'], most * (1 - 1e-9))
        bad = tb['M'].copy(); bad[5, 3, 2] = np.nan
        with self.assertRaisesRegex(ValueError, 'not finite') as e: go(bad, .35)
        self.assertNotIsInstance(e.exception, AH.ForceLimit)
        for part, name, limit in ((4, 'stage 1', .35), (5, 'the legs', .11)):                                      # a part that is far too heavy, on each table
            said = {f: self.refused_with(part, f * KG, limit) for f in (1, 10, 100, 1000)}; print('part mass times 1, 10, 100, 1000, table of %s:' % name, said); self.assertEqual(said[1], ''); self.assertIn('limit %.2f Nm' % limit, said[1000])

    def refused_with(self, part, kg, limit):
        w = M.body(RP.WRIST).id; tb = self.on[part]['table']; path, lead = (self.on[1], 0.) if part == 4 else (self.on[2], .5); at = lambda s: np.array([np.interp(np.clip(s - lead, 0., path['t'][-1]), path['t'], c) for c in path['q'].T]).T
        try: AH.planned_forces(M, tb['q0'], at, tb['t'], tb['M'], np.r_[0:6, [M.joint(n).dofadr[0] for n in RP.LEG_NAMES]], self.NAMES, w, kg, self.WP[:3, 3] + COM, limit) if kg != KG else self.assertLess(np.abs(AH.planned_forces(M, tb['q0'], at, tb['t'], tb['M'], np.r_[0:6, [M.joint(n).dofadr[0] for n in RP.LEG_NAMES]], self.NAMES, w, kg, self.WP[:3, 3] + COM, limit) - tb['uv']).max(), 1e-12)      # the call built here is that of the table, up to rounding. 1e-12 Nm and not zero, because the rows of the table are joined with those of the rest before and after it in another way than here: the sums are added up in another order, which gave 3.4e-17 Nm on 25 Dec
        except AH.ForceLimit as e: return str(e)
        return ''

    def test_tables_and_setting_have_to_agree(self):
        """Each table with and without the field, and with a flag that does not fit it, under every word of the setting, at the start and at the change: refused by name unless all agree. Tables without the flag (made before this setting) count as off."""
        s = (self.off[0], np.zeros(43), np.zeros(3), self.IMU)
        for word, want in (('off', (False, False)), ('stage1', (True, False)), ('all', (True, True))):
            for first in (self.off, self.on):
                for second in (self.off, self.on):
                    L, b, two = RP.PathLaw(M, KG, COM, pelvis, forces=word), first[4], second[5]; good = [(x is self.on) == w for x, w in zip((first, second), want)]
                    with self.subTest(word, good=good):
                        if good[0]: L.start(0., s, np.zeros(12), b)
                        else:
                            with self.assertRaisesRegex(ValueError, 'table of stage1 .* the setting is %s$' % word): L.start(0., s, np.zeros(12), b)
                        if good[1]: L.extend(two)
                        else:
                            with self.assertRaisesRegex(ValueError, 'table of legs .* the setting is %s$' % word): L.extend(two)
        for tb, drop, word, ok in ((self.off, 'forces', 'off', True), (self.on, 'forces', 'all', False), (self.on, 'forces', 'stage1', False), (self.on, 'uv', 'all', False), (self.on, 'uv', 'off', False)):
            with self.subTest(drop, word=word):
                x = {k: v for k, v in tb[4]['table'].items() if k != drop}; L = RP.PathLaw(M, KG, COM, pelvis, forces=word)
                if ok: L._settings(x, 'stage1')
                else:
                    with self.assertRaisesRegex(ValueError, 'the setting is'): L._settings(x, 'stage1')

    def test_retake_renews_the_reference_of_the_left_arm(self):
        """The real law of the take-over, built with one pose of the left arm and taken again (retake) with another: with the term it then gives the torque of the law without it, to the last bit. Before the retake it does not."""
        j = stand(); later = j.copy(); later[int(M.joint('left_elbow_joint').qposadr[0]) - 7] += .2; w = M.body(RP.WRIST).id; p, imu = pelvis(j, self.IMU); torque = {}
        for on in ('0', '1'):
            with mock.patch.dict(os.environ, TRIM_LEFT_ARM_TERM=on): law = AH.build_hold_law(M, np.tile(j[AQ], (2, 1)), self.NAMES, j, imu, p, w, KG, self.WP, COM, split_prep=True)
            law = law[0] if isinstance(law, tuple) else law; self.assertIs(law.left_on, on == '1')
            for again in (False, True):
                if again: self.assertIsNotNone(law.retake(later, imu, p, self.WP), law.linear_status)
                law.start(0., later, imu); torque[on, again] = law.step(1e-3, later, np.zeros(43), imu, np.zeros(3))
        self.assertGreater(np.abs(torque['1', False] - torque['0', False]).max(), .01); self.assertTrue(np.array_equal(torque['1', True], torque['0', True]))

    def test_nothing_of_it_in_the_take_over(self):
        """The law of the take-over is made without the setting, whatever it is: no field, the same torque bit for bit. And on two equal rows, as the carry makes them, both forces are zero."""
        j = stand(); rows = np.tile(j[AQ], (2, 1)); w = M.body(RP.WRIST).id; p, imu = pelvis(j, self.IMU); out = []
        for word in ('off', 'all'):
            with mock.patch.dict(os.environ, TRIM_LEG_FORCES=word): law = AH.build_hold_law(M, rows, self.NAMES, j, imu, p, w, KG, self.WP, COM, att_weight=0.)
            law = law[0] if isinstance(law, tuple) else law; self.assertIsNone(law.uv); law.start(0., j, imu, u_prev=np.zeros(12), blend_s=.5); out.append(np.array([law.step(k * 1e-3, j, np.zeros(43), imu, np.zeros(3)) for k in range(600)]))
        self.assertTrue(np.array_equal(*out)); q0 = self.on[4]['table']['q0']
        tb = AH.build_arm_table(M, q0, [0., .01], rows, self.NAMES, 0., 1.01, w, KG, att_weight=0., part_com=self.WP[:3, 3] + COM, forces=True, forces_max_nm=.35); self.assertEqual(float(np.abs(tb['uv']).max()), 0.)


if __name__ == '__main__':
    unittest.main()
