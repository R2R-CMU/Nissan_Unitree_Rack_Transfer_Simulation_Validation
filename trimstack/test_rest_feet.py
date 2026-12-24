"""Rest pose from the feet gate: transit fit, interface and the port's equality with the rest-pose branch.

The recorded-run tests read REST_FEET_RUN (a transit run directory with carry/, insert_inputs.npz and bus.npz) and TRIM_ROOT.
They skip when those are not set. Expected values are the rest-pose branch outputs on that run (feet gate 30.60 s)."""
import math
import os
import pathlib
import unittest

import numpy as np

from trimstack import rest_feet as F


def _GateNoFace(*a, **k):
    """Fit and odometry tests: the face check is tested separately (FaceCheck)."""
    return F.RestFromFeetGate(*a, face_required=False, **k)
from trimstack import rest_pose as RP
from trimstack.transfer_place import PLACE_BASE_Z
from unittest import mock

GATE_S = 30.60
RUN = os.environ.get('REST_FEET_RUN')
ROOT = pathlib.Path(os.environ['TRIM_ROOT']) if os.environ.get('TRIM_ROOT') else None
SEED_RANGE = 0.5100                       # transit odometry seed used by the recorded tests
EXPECT = {32.0: (0.44527161718603137, 5.87271657785155e-05, -0.06737707249909138),
          34.0: (0.4454417454086152, -9.543961523134953e-06, -0.06734404784464992),
          36.0: (0.44563520988863176, 0.00011833895042482691, -0.06710807326473006)}


def _load():
    run = pathlib.Path(RUN)
    bus = np.load(run / 'bus.npz')['sensors']
    ins = np.load(run / 'insert_inputs.npz')
    t_ins = ins['t'].ravel(); att = ins['attitude']
    frames = {}
    for p in (run / 'carry').glob('*.npz'):
        k = int(p.name[:5])
        if GATE_S * 1000 - 1 <= k <= 36600 + 1:
            frames[k] = np.load(p)['depth']
    q_gate = att[int(np.argmin(np.abs(t_ins - GATE_S)))]
    return bus, frames, q_gate


def _full(depth):
    return np.repeat(np.repeat(np.asarray(depth), 2, 0), 2, 1)


@unittest.skipUnless(RUN and ROOT, 'REST_FEET_RUN and TRIM_ROOT needed')
class RecordedRun(unittest.TestCase):
    def setUp(self):
        self.bus, self.frames, self.q_gate = _load()
        p = mock.patch.object(F, 'DEST_FIT_IMU_YAW', True); p.start(); self.addCleanup(p.stop)

    def test_transit_fit_matches_rest_pose_branch(self):
        for t, (rng, heading_expect, lat) in ((k, v) for k, v in EXPECT.items()):
            k = int(round(t * 1000))
            fused = RP.AttitudeFusion(self.q_gate)
            for j in range(int(round(GATE_S * 1000)), k + 1):
                fused.update(self.bus[j, 86:89], self.bus[j, 89:92])
            f = F.transit_rest_fit(_full(self.frames[k]), self.bus[k, :43], fused.q.copy(), SEED_RANGE, ROOT, flag_yaw=True)
            self.assertIsNotNone(f)
            np.testing.assert_allclose([f[0], f[1], f[2]], [rng, heading_expect, lat], rtol=0, atol=1e-9)

    def test_seed_sensitivity_below_0p1_mm(self):
        # measured: 5.6 um between seeds 0.43 and 0.51 m at 36.0 s (the fit is not exactly seed independent)
        k = 36000
        fused = RP.AttitudeFusion(self.q_gate)
        for j in range(int(round(GATE_S * 1000)), k + 1):
            fused.update(self.bus[j, 86:89], self.bus[j, 89:92])
        a = F.transit_rest_fit(_full(self.frames[k]), self.bus[k, :43], fused.q.copy(), 0.43, ROOT, flag_yaw=True)
        b = F.transit_rest_fit(_full(self.frames[k]), self.bus[k, :43], fused.q.copy(), 0.51, ROOT, flag_yaw=True)
        self.assertLess(abs(a[0] - b[0]), 1e-4)

    def test_interface_accepts_at_32_s_with_record_fields(self):
        bus, frames, q_gate = self.bus, self.frames, self.q_gate
        def fit(depth, joints, q, b):
            return F.transit_rest_fit(_full(depth), joints, q, SEED_RANGE, ROOT, flag_yaw=True)
        obj = _GateNoFace(q_gate, GATE_S, fit, SEED_RANGE, odo_xy=(-0.449, -0.0541))
        rec = None
        for k in range(int(round(GATE_S * 1000)), 36601):
            out = obj.step(k * 0.001, bus[k, 86:89], bus[k, 89:92], bus[k, :43], depth=frames.get(k))
            if out is not None:
                rec = out
                break
        self.assertIsInstance(rec, dict)
        self.assertEqual(set(rec), {'x', 'y', 'z', 'yaw', 'attitude', 'sigma', 't', 'err_bound'})
        self.assertAlmostEqual(rec['t'], 32.0, places=6)
        self.assertAlmostEqual(rec['x'], -EXPECT[32.0][0], places=9)
        self.assertAlmostEqual(rec['y'], EXPECT[32.0][2], places=9)
        self.assertEqual(rec['z'], PLACE_BASE_Z)
        self.assertEqual(len(rec['attitude']), 4)
        self.assertTrue(all(k in rec['sigma'] for k in ('x', 'y', 'yaw_deg')))
        self.assertAlmostEqual(RP.quat_yaw_deg(rec['attitude']), rec['yaw'], places=9)


class Interface(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(F, 'DEST_FIT_IMU_YAW', True); p.start(); self.addCleanup(p.stop)

    def test_attitude_yaw_consistent_and_record_kept(self):
        # synthetic: gate attitude with yaw, roll and pitch; a fit with a 0.05 rad heading; acceptance after 5 fits
        q0 = RP.euler_zyx_to_quat(math.radians(20.), math.radians(3.), math.radians(-2.))
        fit = lambda depth, joints, q, b: (0.45, 0.05, -0.067)
        obj = _GateNoFace(q0, 10.0, fit, 0.45, odo_xy=(-0.45, -0.067))
        rec = None
        for k in range(1, 3000):
            out = obj.step(10.0 + 0.001 * k, np.zeros(3), np.array([0., 0., 9.81]), np.zeros(43), depth=np.zeros((4, 4)))
            if isinstance(out, dict):
                rec = out
                break
        self.assertIsInstance(rec, dict)
        self.assertAlmostEqual(RP.quat_yaw_deg(rec['attitude']), rec['yaw'], places=9)
        # the accelerometer relaxes roll and pitch and shifts yaw by a few hundredths of a degree; the heading adds 2.86 deg
        self.assertAlmostEqual(rec['yaw'], RP.quat_yaw_deg(q0) + math.degrees(0.05), delta=0.05)
        again = obj.step(99.0, np.zeros(3), np.array([0., 0., 9.81]), np.zeros(43), depth=None)
        self.assertIs(again, rec)
        self.assertEqual(obj.reason, 'accepted')

    def test_non_finite_inputs_refused(self):
        with self.assertRaises(ValueError):
            _GateNoFace(np.array([1., 0, 0, 0]), float('nan'), lambda *a: None, 0.45)
        with self.assertRaises(ValueError):
            _GateNoFace(np.array([1., 0, 0, 0]), None, lambda *a: None, 0.45)

    def test_not_measured_after_limit(self):
        q = np.array([1., 0, 0, 0])
        obj = _GateNoFace(q, 10.0, lambda *a: None, SEED_RANGE, odo_xy=(-0.45, -0.067))
        out = None
        t = 10.0
        for _ in range(int(round((RP.REFUSE_S + 0.5) * 1000))):
            t += 0.001
            res = obj.step(t, np.zeros(3), np.array([0., 0., 9.81]), np.zeros(43), depth=np.zeros((4, 4)))
            if res is not None:
                out = res
                break
        self.assertEqual(out, 'not measured')

    def test_pending_returns_none(self):
        obj = _GateNoFace(np.array([1., 0, 0, 0]), 10.0, lambda *a: None, SEED_RANGE)
        self.assertIsNone(obj.step(10.001, np.zeros(3), np.array([0., 0., 9.81]), np.zeros(43), depth=None))

    def test_transit_fit_needs_yaw_flag(self):
        with self.assertRaises(ValueError):
            F.transit_rest_fit(np.zeros((8, 8)), np.zeros(43), np.array([1., 0, 0, 0]), 0.5, None, model=None, flag_yaw=False)

    def test_missing_seed_refused_at_construction(self):
        with self.assertRaisesRegex(ValueError, 'seed'):
            _GateNoFace(np.array([1., 0, 0, 0]), 10.0, lambda *a: None, None)

    def test_flag_off_refused_at_construction(self):
        with mock.patch.object(F, 'DEST_FIT_IMU_YAW', False):
            with self.assertRaisesRegex(ValueError, 'TRIM_DEST_FIT_IMU_YAW'):
                _GateNoFace(np.array([1., 0, 0, 0]), 10.0, lambda *a: None, 0.45)

    def test_no_seed_returns_none(self):
        self.assertIsNone(F.transit_rest_fit(np.zeros((8, 8)), np.zeros(43), np.array([1., 0, 0, 0]), None, None,
                                             model=object(), flag_yaw=True))


POST_W_M = 0.024       # post width (target_post1_0 half-width 0.012 m, scene geometry)
SLOT_PITCH_M = 0.1410  # slot pitch (scene.json, S01 to S02)


class OdometryGuard(unittest.TestCase):
    """Planted lateral shifts on a synthetic fit at the gate. Default pair (odometry -0.4495, -0.0557; truth -0.4451, -0.0671) is
    SYNTHETIC: it is not one walk's pair. The matched-pair test uses the seven real walk pairs."""
    def setUp(self):
        p = mock.patch.object(F, 'DEST_FIT_IMU_YAW', True); p.start(); self.addCleanup(p.stop)

    def _run(self, shift, odo=(-0.4495, -0.0557), truth_y=-0.0671, truth_x=-0.4451):
        def fit(depth, joints, q, b):
            return (-truth_x, 0.0, truth_y + shift)
        obj = _GateNoFace(RP.euler_zyx_to_quat(0., 0., 0.), 10.0, fit, -truth_x, odo_xy=odo)
        for k in range(1, 5000):
            out = obj.step(10.0 + 0.001 * k, np.zeros(3), np.array([0., 0., 9.81]), np.zeros(43), depth=np.zeros((4, 4)))
            if out is not None:
                return out, obj.reason
        return None, obj.reason

    def test_slot_pitch_shift_refused(self):
        out, reason = self._run(SLOT_PITCH_M)
        self.assertEqual(out, 'not measured')
        self.assertIn('odometry guard: lateral', reason)

    def test_post_width_shift_matched_pairs(self):
        # Matched pairs from the seven walks (odometry at walk end, true lateral at the same time); study output not in this repository.
        # A planted fit = truth + 24 mm / -24 mm. Symmetric window +-58 mm: the post width is not separated on these seven.
        # (odometry x, odometry y, truth x, truth y)
        pairs = [(-0.449, -0.0541, -0.443, -0.0655), (-0.4495, -0.0557, -0.4475, -0.0695), (-0.5075, -0.0479, -0.522, -0.0865),
                 (-0.4827, -0.0385, -0.4887, -0.0662), (-0.51, -0.0249, -0.5085, -0.0468), (-0.4896, -0.0258, -0.4886, -0.0452),
                 (-0.5136, -0.0561, -0.5202, -0.0834)]
        for i, (ox, oy, tx, ty) in enumerate(pairs):
            out, reason = self._run(POST_W_M, odo=(ox, oy), truth_y=ty, truth_x=tx)
            self.assertIsInstance(out, dict, reason)                                              # +24 mm accepted on all seven
            out, reason = self._run(-POST_W_M, odo=(ox, oy), truth_y=ty, truth_x=tx)
            if i == 2:
                self.assertEqual(out, 'not measured'); self.assertIn('odometry guard: lateral', reason)     # s22: -24 mm refused
            else:
                self.assertIsInstance(out, dict, reason)
            out, reason = self._run(0.0, odo=(ox, oy), truth_y=ty, truth_x=tx)
            self.assertIsInstance(out, dict, reason)                                              # true fit accepted

    def test_non_finite_fit_reasons(self):
        out, reason = self._run(float('nan'))
        self.assertEqual(out, 'not measured')
        self.assertIn('fit_not_finite', reason)

    def test_nan_odometry_refused(self):
        out, reason = self._run(SLOT_PITCH_M, odo=(float('nan'), float('nan')))
        self.assertEqual(out, 'not measured')
        self.assertIn('no odometry', reason)

    def test_range_shift_refused(self):
        def fit(depth, joints, q, b):
            return (0.4451 + 0.05, 0.0, -0.0671)
        obj = _GateNoFace(RP.euler_zyx_to_quat(0., 0., 0.), 10.0, fit, 0.4451, odo_xy=(-0.4495, -0.0557))
        for k in range(1, 5000):
            out = obj.step(10.0 + 0.001 * k, np.zeros(3), np.array([0., 0., 9.81]), np.zeros(43), depth=np.zeros((4, 4)))
            if out is not None:
                break
        self.assertEqual(out, 'not measured')
        self.assertIn('odometry guard: range', obj.reason)

    def test_lateral_window_edges(self):
        # fit - odometry inside +-0.0580 is accepted; just outside is refused (odometry at the origin)
        inside_hi = self._run(0.0570, odo=(-0.4495, 0.0), truth_y=0.0)[0]
        outside_hi = self._run(0.0590, odo=(-0.4495, 0.0), truth_y=0.0)[0]
        inside_lo = self._run(-0.0570, odo=(-0.4495, 0.0), truth_y=0.0)[0]
        outside_lo = self._run(-0.0590, odo=(-0.4495, 0.0), truth_y=0.0)[0]
        self.assertIsInstance(inside_hi, dict)
        self.assertEqual(outside_hi, 'not measured')
        self.assertIsInstance(inside_lo, dict)
        self.assertEqual(outside_lo, 'not measured')

    def test_negative_slot_pitch_refused(self):
        out, reason = self._run(-SLOT_PITCH_M)
        self.assertEqual(out, 'not measured')
        self.assertIn('odometry guard: lateral', reason)

    def test_negative_range_shift_refused(self):
        def fit(depth, joints, q, b):
            return (0.4451 - 0.05, 0.0, -0.0671)
        obj = _GateNoFace(RP.euler_zyx_to_quat(0., 0., 0.), 10.0, fit, 0.4451, odo_xy=(-0.4495, -0.0557))
        for k in range(1, 5000):
            out = obj.step(10.0 + 0.001 * k, np.zeros(3), np.array([0., 0., 9.81]), np.zeros(43), depth=np.zeros((4, 4)))
            if out is not None:
                break
        self.assertEqual(out, 'not measured')
        self.assertIn('odometry guard: range', obj.reason)

    def test_malformed_odometry_refuses_without_raising(self):
        for bad in ((None, None), {'x': -0.449, 'y': -0.0541}, (-0.449,), (), 'ab', (float('inf'), 0.0)):
            out, reason = self._run(0.0, odo=bad)
            self.assertEqual(out, 'not measured', repr(bad))
            self.assertIn('no odometry', reason, repr(bad))

    def test_no_odometry_refused(self):
        out, reason = self._run(0.0, odo=None)
        self.assertEqual(out, 'not measured')
        self.assertIn('no odometry', reason)


class FrameConversion(unittest.TestCase):
    def test_rack_in_base_is_inverse_of_pelvis_pose(self):
        rec = dict(x=-0.4451, y=-0.0671, z=0.7842, yaw=13.49)
        p_rb, yaw_rb = F.rack_in_base(rec)
        # invert the rack-in-base pose: p = -Rz(-yaw_rb) p_rb
        a = -math.radians(yaw_rb)
        R = np.array([[math.cos(a), -math.sin(a), 0.], [math.sin(a), math.cos(a), 0.], [0., 0., 1.]])
        back = -R @ p_rb
        np.testing.assert_allclose(back, [rec['x'], rec['y'], rec['z']], atol=1e-12)
        self.assertAlmostEqual(-yaw_rb, rec['yaw'], places=12)

    def test_rack_in_base_numeric(self):
        p_rb, yaw_rb = F.rack_in_base(dict(x=-0.45, y=0.0, z=0.0, yaw=0.0))
        np.testing.assert_allclose(p_rb, [0.45, 0.0, 0.0], atol=1e-12)
        self.assertAlmostEqual(yaw_rb, 0.0, places=12)

    def test_err_bound_exported(self):
        self.assertIn('x', F.ERR_BOUND); self.assertIn('yaw_deg', F.ERR_BOUND)
        self.assertIn('largest of 10', F.ERR_BOUND['basis'])


import pathlib as _pl

ARM_ROOT = os.environ.get('TRIM_ROOT')


@unittest.skipUnless(ARM_ROOT, 'TRIM_ROOT needed (approach model for the planted ray-cast)')
class PlantedArm(unittest.TestCase):
    """Synthetic depth frame: ray-cast of the approach model at zero joints, the pelvis at (x, y), level, yaw 0.
    With the right arm in front of the post the transit fit gives a stable wrong lateral (reviewer case, +327 mm at
    x = -0.51, y = -0.067). Hiding the right arm restores the lateral. The odometry guard must refuse the first case."""

    @classmethod
    def setUpClass(cls):
        import mujoco as mj
        from trimstack.motion import _model
        from trimstack.vision import intrinsics
        cls.mj = mj
        cls.root = _pl.Path(ARM_ROOT)
        cls.m = _model(cls.root)
        cls.H, cls.W = 270, 480
        cls.K = intrinsics((cls.H, cls.W))
        cls.right = [g for g in range(cls.m.ngeom) if 'right' in cls.m.body(cls.m.geom_bodyid[g]).name
                     and any(k in cls.m.body(cls.m.geom_bodyid[g]).name for k in ('shoulder', 'elbow', 'wrist', 'hand'))]

    def ray_depth(self, x, y, hide=()):
        mj, m, H, W, K = self.mj, self.m, self.H, self.W, self.K
        d = mj.MjData(m)
        d.qpos[:3] = [x, y, F.PLACE_BASE_Z]; d.qpos[3:7] = [1, 0, 0, 0]; d.qpos[7:] = np.zeros(43)
        mj.mj_kinematics(m, d); mj.mj_camlight(m, d)
        c = d.cam('g1_head_rgb'); o = c.xpos.copy(); R = c.xmat.reshape(3, 3).copy()
        for g in hide:
            d.geom_xpos[g] = [0, 0, -50]
        v, u = np.mgrid[0:H, 0:W]
        a = np.stack([(u - K[0, 2]) / K[0, 0], (K[1, 2] - v) / K[1, 1], -np.ones_like(u, float)], -1).reshape(-1, 3)
        n = np.linalg.norm(a, axis=1); w = (a / n[:, None]) @ R.T
        gid = np.full(H * W, -1, np.int32); sdist = np.full(H * W, -1.)
        mj.mj_multiRay(m, d, o, w.ravel(), None, 1, -1, gid, sdist, None, H * W, 10.)
        return np.where(sdist > 0, sdist / n, 0.).reshape(H, W).astype(np.float32)

    def test_arm_in_front_gives_wrong_lateral_and_guard_refuses(self):
        x, y = -0.51, -0.067
        dep = self.ray_depth(x, y)
        f = F.transit_rest_fit(dep, np.zeros(43), np.array([1., 0, 0, 0]), -x, self.root, flag_yaw=True)
        self.assertIsNotNone(f)
        self.assertGreater(abs(f[2] - y), 0.2)                       # stable wrong lateral without the guard
        self.assertEqual(F.odometry_guard(f[0], f[2], (x, y)), 'odometry guard: lateral')

    def test_arm_hidden_gives_true_lateral_and_guard_accepts(self):
        x, y = -0.51, -0.067
        dep = self.ray_depth(x, y, hide=self.right)
        f = F.transit_rest_fit(dep, np.zeros(43), np.array([1., 0, 0, 0]), -x, self.root, flag_yaw=True)
        self.assertIsNotNone(f)
        self.assertLess(abs(f[2] - y), 0.002)
        self.assertIsNone(F.odometry_guard(f[0], f[2], (x, y)))




@unittest.skipUnless(ROOT, 'TRIM_ROOT needed (approach model)')
class TimeMatch(unittest.TestCase):
    """A picture whose time differs from the attitude/joint row time by more than 20 ms is refused by name."""

    def setUp(self):
        p = mock.patch.object(F, 'DEST_FIT_IMU_YAW', True); p.start(); self.addCleanup(p.stop)

    def _feeder(self):
        return F.GateFeeder(RP.euler_zyx_to_quat(0., 0., 0.), 10.0, 0.45, (-0.45, -0.067), ROOT)

    def test_picture_25_ms_off_is_refused_by_name(self):
        obj = self._feeder()
        row = np.zeros(94)
        obj.tick(10.0, row, depth=np.zeros((540, 960)), t_depth=10.0 - 0.025)
        self.assertEqual(obj.dropped['time_mismatch'], 1)
        self.assertIn('time_mismatch x1', obj.reason)

    def test_picture_within_20_ms_is_passed_on(self):
        obj = self._feeder()
        row = np.zeros(94)
        obj.tick(10.0, row, depth=np.zeros((540, 960)), t_depth=10.0 - 0.015)
        self.assertEqual(obj.dropped['time_mismatch'], 0)




class NoSilentEnd(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(F, 'DEST_FIT_IMU_YAW', True); p.start(); self.addCleanup(p.stop)

    """Every outcome of RestFromFeetGate ends with a reason: 'accepted', or 'not measured' with the reason text. No pending end."""

    def _run(self, fit, depth_every=None):
        q = np.array([1.0, 0, 0, 0])
        g = F.RestFromFeetGate(q, 30.6, fit, 0.4, odo_xy=(-0.4, 0.0), face_required=False)
        joints = np.zeros(43)
        out = None
        for k in range(int(round(30.6 * 1000)), int(round((30.6 + 4.2) * 1000)) + 1):
            t = k * 1e-3
            depth = np.zeros((270, 480)) + 1.0 if (depth_every and k % depth_every == 0) else None
            out = g.step(t, np.zeros(3), np.array([0.0, 0.0, 9.81]), joints, depth=depth)
            if out is not None:
                break
        return out, g

    def _assert_reasoned(self, out, g):
        self.assertIsNotNone(out, 'the gate neither accepted nor refused in 4.2 s')
        if out == 'not measured':
            self.assertTrue(g.reason, 'not measured without a reason')

    def test_no_fit_at_all_ends_with_reason(self):
        out, g = self._run(lambda *a: None, depth_every=200)
        self._assert_reasoned(out, g)

    def test_no_pictures_ends_with_reason(self):
        out, g = self._run(lambda *a: None, depth_every=None)
        self._assert_reasoned(out, g)


@unittest.skipUnless(ROOT, 'TRIM_ROOT needed (approach model)')
class FeederWiring(unittest.TestCase):
    """GateFeeder.tick driven past gate + 1 s: the coarse start runs in the tick, its refusal ends the gate by name, an accepted
    choice holds the later fits, and non-finite times are refused."""

    def setUp(self):
        p = mock.patch.object(F, 'DEST_FIT_IMU_YAW', True); p.start(); self.addCleanup(p.stop)

    def _feeder(self):
        return F.GateFeeder(RP.euler_zyx_to_quat(0., 0., 0.), 10.0, 0.45, (-0.45, -0.067), ROOT)

    def _drive(self, obj, t_end=11.5):
        row = np.zeros(94); row[89:92] = [0.0, 0.0, 9.81]
        pic = np.ones((540, 960))
        out = None
        for k in range(10000, int(round(t_end * 1000)) + 1):
            t = k * 1e-3
            due = k % 200 == 0 and t >= 10.0 + 1.0
            out = obj.tick(t, row, depth=pic if due else None, t_depth=t if due else None)
            if out is not None:
                break
        return out

    def test_refused_choice_ends_the_gate_by_name(self):
        from trimstack import start_choice as SC
        obj = self._feeder()
        with mock.patch.object(SC, 'coarse_start', lambda *a, **k: dict(status='refused', reason='ambiguous')):
            out = self._drive(obj)
        self.assertEqual(out, 'not measured')
        self.assertEqual(obj.coarse, 'refused')
        self.assertIn('coarse start refused: ambiguous', obj.reason)

    def test_accepted_choice_holds_a_later_fit_20_mm_off(self):
        from trimstack import start_choice as SC
        obj = self._feeder()
        chosen = dict(status='accepted', range=0.45, lat=-0.067, yaw_deg=0.0, score=0.003, second=None, seed=0.0)
        with mock.patch.object(SC, 'coarse_start', lambda *a, **k: chosen), \
                mock.patch.object(F, 'transit_rest_fit', lambda *a, **k: (0.45, 0.0, -0.047)):
            self._drive(obj)
        self.assertEqual(obj.coarse, 'accepted')
        self.assertEqual(obj.gate.hold_lat, -0.067)
        self.assertGreaterEqual(obj.gate.refusals.get('coarse_mismatch', 0), 1)
        self.assertIsNone(obj.gate._result)

    def test_non_finite_bus_row_refused_by_name(self):
        obj = self._feeder()
        row = np.zeros(94); row[86] = float('nan')
        with self.assertRaisesRegex(ValueError, 'non-finite gyro'):
            obj.tick(10.0, row)

    def test_non_finite_time_refused(self):
        obj = self._feeder()
        with self.assertRaises(ValueError):
            obj.tick(float('nan'), np.zeros(94))

    def test_nan_picture_time_is_a_time_mismatch(self):
        obj = self._feeder()
        obj.tick(10.0, np.zeros(94), depth=np.ones((540, 960)), t_depth=float('nan'))
        self.assertEqual(obj.dropped['time_mismatch'], 1)


if __name__ == '__main__':
    unittest.main()
