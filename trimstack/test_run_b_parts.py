"""Run B parts: stage 1 file, stand odometry, arm feedforward, path law. No simulation step. Needs TRIM_ROOT.
The proof against the bench runs when RUN_B_BENCH_REF names the reference (npz made by the frozen bench module: q0, v, u_prev, com_w, mp, u, blend_off,
tab_*) and RUN_B_BENCH_PATH the path file of the bench. Run: python -B -m trimstack.test_run_b_parts"""
import hashlib
import io
import os
import tempfile
import unittest

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from . import armhold_law as AH
from . import run_b_parts as RP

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
        with TL.Case().short():
            r = TL.Rig(law=law, posture=stand(), late='mark', change=dict(plan=dict(path=path))).run()                         # mark: the tables take longer than the short slots here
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

    @unittest.skipUnless(REF and BENCH, 'RUN_B_BENCH_REF / RUN_B_BENCH_PATH unset: bench proof not run')
    def test_table_of_stage_1_and_first_torque_equal_the_bench(self):
        """Same inputs as the bench (scene model, start state, part centre): every row of the bench table up to 11.5 s, that is stage 1 and the standstill
        after it, is bit-equal. arm_rows, wy_rows, qdd: the time grid of the file has a rounding of 4e-15 s against row * 0.01."""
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
        L.start(0., (q0[7:50], v[6:49], v[3:6], q0[3:7]), B['u_prev'], live); u = L.torque(0., (q0[7:50], v[6:49], v[3:6], q0[3:7]), 'stage1', 0., 9.56)
        self.assertTrue(np.abs(u - B['u']).max() < 1e-12 and np.abs(L.law.blend_off - B['blend_off']).max() < 1e-3)


if __name__ == '__main__':
    unittest.main()
