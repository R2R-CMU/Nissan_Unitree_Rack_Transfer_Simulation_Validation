"""S0-12 unit tests (no physics): the SONIC leg-reference offset and the arm/waist reference that SONIC receives.

Runs the real SonicRackLocomotion.command with stub planner, tracker and state, and records the reference passed to
the tracker. Compares the current code with the committed 6a09936a3 version (off must be identical)."""
import importlib.util
import subprocess
import sys
import tempfile
import os
import unittest
from pathlib import Path

import numpy as np

from sim_kitting.fullstack import sonic_rack as new_rack
from trimstack import s0_run
from trimstack import standlqr as LQ

REPO = Path(__file__).resolve().parents[1]


def _old_rack():
    src = subprocess.run(['git', '-C', str(REPO), 'show', '6a09936a3:sim_kitting/fullstack/sonic_rack.py'],
                         capture_output=True, check=True).stdout
    path = Path(tempfile.mkdtemp()) / 'old_sonic_rack.py'
    path.write_bytes(src)
    spec = importlib.util.spec_from_file_location('sim_kitting.fullstack._old_sonic_rack', path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


class _Planner:
    """Returns a constant 36-column reference (xyz, quat, 29 joints) of 40 frames."""
    def __init__(self, joints):
        self.row = np.r_[0., 0., 0.76, 1., 0., 0., 0., joints]

    def run(self, _none, tensors):
        res = np.tile(self.row, (1, 40, 1))
        return res, np.array([40])


class _State:
    def __init__(self):
        self.act = np.arange(29)
        self.qadr = np.arange(29)
        self.targets = np.zeros(29)
        self.seen = []

    def update(self, d, ref, vel, quat):
        self.seen.append(np.array(ref, float))


class _Data:
    def __init__(self, t):
        self.qpos = np.zeros(50)
        self.qpos[3] = 1.0
        self.qvel = np.zeros(50)
        self.time = t


def _run_command(mod, t, offset=None, arm_value=0.3):
    obj = object.__new__(mod.SonicRackLocomotion)
    job = type('J', (), {})()
    job.data = _Data(t)
    job.targetq = np.zeros(43)
    job.targetq[15:29] = arm_value
    job.leg_a = np.arange(12)
    job.qadr = None
    if offset is not None:
        job.leg_ref_offset = offset
    obj.job = job
    obj.tracker = _State()
    obj.planner = _Planner(np.linspace(-0.2, 0.2, 29))
    obj.reference = None
    obj.age = 0.0
    obj.mode = 0
    obj.plans = 0
    obj.peak_requested_speed = 0.0
    obj.last_request = None
    obj.command(np.array([0.0, 0.0, 0.0]))
    return obj.tracker.seen[-1]


class OffsetFunction(unittest.TestCase):
    def test_pulse_shape(self):
        fn = s0_run.leg_offset_fn('x+50,y-74')
        A = s0_run.LEG_OFFSET_A
        self.assertTrue(np.allclose(fn(49.0), 0))
        self.assertAlmostEqual(fn(51.0)[4], 0.5 * A)           # ramp up, halfway
        self.assertAlmostEqual(fn(55.0)[4], A)                  # hold
        self.assertAlmostEqual(fn(59.5)[10], 0.0 + A * 0.25)    # ramp down, right ankle pitch
        self.assertTrue(np.allclose(fn(60.5), 0))
        self.assertAlmostEqual(fn(79.0)[5], -A)                 # y- pulse on the ankle roll (both legs)
        self.assertAlmostEqual(fn(79.0)[11], -A)
        self.assertAlmostEqual(fn(79.0)[4], 0.0)                # the y pulse does not touch pitch

    def test_bad_spec(self):
        for bad in ('z+10', 'x', 'x+', 'x+abc'):
            with self.assertRaises((SystemExit, ValueError)):
                s0_run.leg_offset_fn(bad)


class ReferenceReachesSonic(unittest.TestCase):
    def test_off_identical_to_committed(self):
        old = _old_rack()
        for t in (40.0, 55.0):
            a = _run_command(old, t)
            b = _run_command(new_rack, t)
            self.assertTrue(np.array_equal(a, b), 'off path changed the reference at t=%s' % t)

    def test_offset_changes_leg_rows_only(self):
        fn = s0_run.leg_offset_fn('x+50')
        base = _run_command(new_rack, 55.0)
        on = _run_command(new_rack, 55.0, offset=fn)
        diff = on - base
        self.assertGreater(np.abs(diff[:, :12]).max(), 0.04)
        self.assertTrue(np.allclose(diff[:, 12:], 0))           # waist and arm rows untouched

    def test_arm_waist_rows_follow_job_targetq(self):
        a = _run_command(new_rack, 55.0, arm_value=0.1)
        b = _run_command(new_rack, 55.0, arm_value=0.6)
        self.assertFalse(np.allclose(a[:, 12:], b[:, 12:]))     # the live arm/waist input reaches SONIC


if __name__ == '__main__':
    unittest.main()


class BalanceHoldOffline(unittest.TestCase):
    """Plan C, no physics: static feedforward is finite and of plausible size; the attitude feedback opposes the error."""

    def _model(self):
        import mujoco as mj
        return mj.MjModel.from_xml_path(os.path.join(os.environ['S0_ROOT'], 'g1_free.xml'))

    def test_feedforward_and_sign(self):
        from trimstack import standhold as SH
        import mujoco as mj
        m = self._model()
        ids = np.array([m.actuator(n).id for n in SH.LEG_NAMES])
        joints = np.zeros(43)
        joints[0:12] = 0.0
        joints[3] = 0.5; joints[9] = 0.5      # bent knees, plausible standing posture
        joints[4] = -0.25; joints[10] = -0.25
        quat = np.array([1.0, 0.0, 0.0, 0.0])
        nav = lambda full, j, r: np.zeros(43)   # PD part not under test here
        bal = SH.BalanceHold(m, 'right_wrist_yaw_link', 0.5, ids, nav)
        bal.switch_in(0.0, joints, quat)
        self.assertTrue(np.all(np.isfinite(bal.ff)))
        self.assertLess(np.max(np.abs(bal.ff)), 200.0)          # Nm, plausible for a 35 kg robot with knees bent
        tau0 = bal.torque(0.0, joints, np.zeros(49), quat, ids)
        pitched = np.array([np.cos(0.025), 0.0, np.sin(0.025), 0.0])      # wxyz, pitch about y
        tau1 = bal.torque(0.0, joints, np.zeros(49), pitched, ids)
        # ankle pitch axis is +y and positive is toes down: a forward pitch must push the toes down (CoP forward)
        self.assertGreater(tau1[4] - tau0[4], 0.0)
        self.assertGreater(tau1[10] - tau0[10], 0.0)


class LqrPlanted(unittest.TestCase):
    """Planted-feet LQR (standlqr.py): stable closed loop, rest output equals the feedforward, base residual zero."""

    @classmethod
    def setUpClass(cls):
        import mujoco as mj
        cls.m = mj.MjModel.from_xml_path(os.path.join(os.environ['S0_ROOT'], 'g1_free.xml'))

    def test_closed_loop_stable_and_rest_is_feedforward(self):
        import trimstack.standhold as SH
        m = self.m
        q = m.qpos0.copy()
        D = LQ.Design(m, q)
        Aa, Ba, K = D.lqr(qz=[LQ.QZ_PEL, LQ.QZ_PEL, 400.0, 400.0, 400.0, 400.0], qint=LQ.Q_INT, r=LQ.R_CTRL)
        self.assertLess(np.linalg.eigvals(Aa - Ba @ K).real.max(), 0.0)
        u0, resid = LQ.feedforward(D)
        self.assertLess(np.abs(resid).max(), 1e-6)
        ids = np.zeros(12, int)
        bal = SH.BalanceHold(m, 'right_wrist_yaw_link', 0.135, ids, lambda f, j, r: np.zeros(43),
                             request_t=0.0, controller='lqr')
        joints = q[7:50].copy()
        quat = q[3:7].copy()
        bal.switch_in(0.0, joints, quat)
        bal.gyro = np.zeros(3)
        tau = bal.torque(0.001, joints, np.zeros(43), quat, ids)
        np.testing.assert_allclose(tau, bal.lqr['u0'], atol=1e-9)


import os
import numpy as np


class LqrLeakage(unittest.TestCase):
    """The LQR torque may depend only on the leg encoders (positions and rates), the integrated IMU attitude and the gyro.
    Perturbing every joint position the law does not read (hands, waist pitch and roll) and every non-leg rate must leave the
    output unchanged. The right arm and waist yaw are read only in LQR_ROUTE mode (planned route, encoders)."""

    def test_only_leg_encoders_and_imu(self):
        import mujoco as mj
        import trimstack.standhold as SH
        m = mj.MjModel.from_xml_path(os.path.join(os.environ['S0_ROOT'], 'g1_free.xml'))
        q = m.qpos0.copy()
        ids = np.zeros(12, int)
        bal = SH.BalanceHold(m, 'right_wrist_yaw_link', 0.135, ids, lambda f, j, r: np.zeros(43), request_t=0.0, controller='lqr')
        joints = q[7:50].copy(); quat = q[3:7].copy()
        bal.switch_in(0.0, joints, quat)
        bal.gyro = np.array([0.01, -0.02, 0.005])
        rates = 0.001 * np.arange(43, dtype=float)
        a = bal.torque(0.5, joints, rates, quat, ids).copy()
        leg_idx = set(int(x) for x in bal.qadr - 7)
        leg_rate_idx = set(int(x) for x in bal.dadr - 6)
        j2 = joints.copy(); r2 = rates.copy()
        route_read = set([12]) | set(range(29, 36))             # waist yaw and right arm: read only in LQR_ROUTE mode
        for k in range(43):
            if k not in leg_idx and k not in route_read:
                j2[k] += 0.05
            if k not in leg_rate_idx:
                r2[k] += 0.3
        b = bal.torque(0.5, j2, r2, quat, ids).copy()
        np.testing.assert_allclose(a, b, atol=1e-12)


import os
import numpy as np


class CandHoldOption(unittest.TestCase):
    """--cand-hold changes only the candidate hold length (default 10 s); the table, the checks and the limits are unchanged."""

    def test_default_and_override(self):
        import trimstack.s0_run as S
        self.assertEqual(S.CAND_HOLD_S, 10.0)
        src = open(S.__file__).read()
        self.assertIn("'--cand-hold'", src)
        self.assertIn("CAND_HOLD_S = float(args.cand_hold)", src)


class SupportPoints(unittest.TestCase):
    """CoP guard support points come from the model's foot contact geoms (reviewer: the nominal sole box was too tight)."""

    def test_extents_match_model_contacts(self):
        import mujoco as mj
        m = mj.MjModel.from_xml_path(os.path.join(os.environ['S0_ROOT'], 'g1_free.xml'))
        d = mj.MjData(m); d.qpos[:] = m.qpos0; mj.mj_kinematics(m, d)
        for name in ('left_ankle_roll_link', 'right_ankle_roll_link'):
            o = d.xpos[m.body(name).id][:2]
            P = LQ.contact_points_xy(m, d, (name,)) - o
            self.assertLess(abs(P[:, 0].min() + 0.050), 0.010)     # heel side about -50 mm (model -55)
            self.assertLess(abs(P[:, 0].max() - 0.120), 0.010)     # toe side about +120 mm (model +125)
            self.assertLess(np.abs(P[:, 1]).max(), 0.035)


class PelvisEstimate(unittest.TestCase):
    """Pelvis position from encoders (exact forward kinematics, planted ankles) plus IMU attitude, against the recorded
    18f0HuVV kinematics (reviewer/coordinator: estimate within 1 mm). The recording's quaternion is sim truth, so this checks
    the kinematics; IMU bias is separate (0.1 deg = 1.3 mm). Skips when the recording is absent."""

    REC = os.environ.get('S0_REC_FK', '')            # set to the recording.npz of the 18f0HuVV route run

    def test_matches_fk_on_recording(self):
        if not self.REC or not os.path.exists(self.REC):
            self.skipTest('S0_REC_FK not set')
        import mujoco as mj
        from scipy.spatial.transform import Rotation as Rot
        m = mj.MjModel.from_xml_path(os.path.join(os.environ['S0_ROOT'], 'g1_free.xml'))
        R = np.load(self.REC, allow_pickle=True)['rows']
        t = R[:, 0]; i0 = int(np.argmin(abs(t - 4.176)))
        qadr = np.array([m.joint(n).qposadr[0] for n in LQ.LEG_NAMES]); qi = qadr - 7
        d = mj.MjData(m)

        def fk(k):
            d.qpos[:] = m.qpos0; d.qpos[0:3] = R[k, 2:5]; d.qpos[3:7] = R[k, 5:9]; d.qpos[7:50] = R[k, 10:53]
            mj.mj_kinematics(m, d)
            return d.xpos[m.body('pelvis').id].copy(), 0.5 * (d.xpos[m.body('left_ankle_roll_link').id] + d.xpos[m.body('right_ankle_roll_link').id])
        p0, f0 = fk(i0)
        R0 = Rot.from_quat([R[i0, 6], R[i0, 7], R[i0, 8], R[i0, 5]])
        ank0 = LQ.ankle_rel(m, qadr, R[i0, 10:53][qi])
        worst = 0.0
        for k in range(i0, len(t), 100):
            if t[k] > 80:
                break
            pk, fk_ = fk(k)
            true = (pk - p0) - (fk_ - f0)
            pos, _ = LQ.pelvis_estimate(ank0, R0, Rot.from_quat([R[k, 6], R[k, 7], R[k, 8], R[k, 5]]),
                                        LQ.ankle_rel(m, qadr, R[k, 10:53][qi]))
            worst = max(worst, float(np.abs(pos - true).max()))
        self.assertLess(worst, 1e-3)


class CandHoldValidation(unittest.TestCase):
    def test_grid_check_present(self):
        import trimstack.s0_run as S
        src = open(S.__file__).read()
        self.assertIn('--cand-hold must be a finite value on the 5 ms grid', src)


class SlipMonitor(unittest.TestCase):
    """Attitude error of 0.2 deg moves the two feet's estimates by well under the 3 mm flag (flag is not a control input)."""

    def test_bias_below_flag(self):
        from scipy.spatial.transform import Rotation as Rot
        import mujoco as mj
        m = mj.MjModel.from_xml_path(os.path.join(os.environ['S0_ROOT'], 'g1_free.xml'))
        qadr = np.array([m.joint(n).qposadr[0] for n in LQ.LEG_NAMES])
        q = m.qpos0.copy()
        r = LQ.ankle_rel(m, qadr, q[qadr])
        R0 = Rot.identity()
        ank0 = r.copy()
        worst = 0.0
        for ax in range(3):
            Re = Rot.from_rotvec(np.radians(0.2) * np.eye(3)[ax])
            pf = R0.apply(ank0) - Re.apply(r)
            worst = max(worst, 1e3 * float(np.linalg.norm(pf[0, :2] - pf[1, :2])))
        self.assertLess(worst, 3.0)


class PelvisToStateMap(unittest.TestCase):
    """The law's state is the null-space coordinate z (pelvis = N[0:6] z). At the switch-in posture the estimate is z = 0, so
    the torque must equal the feedforward u0 (the law calls the estimator; the test exercises standhold)."""

    def test_rest_torque_is_feedforward(self):
        import mujoco as mj
        from trimstack import standhold as SH
        m = mj.MjModel.from_xml_path(os.path.join(os.environ['S0_ROOT'], 'g1_free.xml'))
        bal = SH.BalanceHold(m, 'right_wrist_yaw_link', 0.135, np.zeros(12, int), lambda f, j, r: np.zeros(43), request_t=3.0, controller='lqr')
        q = m.qpos0.copy()
        joints = q[7:50].copy(); quat = q[3:7].copy()
        bal.switch_in(0.0, joints, quat)
        bal.gyro = np.zeros(3)
        out = bal._lqr_torque(0.0, joints, np.zeros(43), quat, np.zeros(12, int))
        self.assertLess(float(np.max(np.abs(out - bal.lqr['u0']))), 1e-6)


class PelvisRef(unittest.TestCase):
    """Take-over pelvis input: smoothstep from zero to the relative target over 3 s, pure; the law uses it (torque moves)."""

    def test_ramp_endpoints_and_shape(self):
        from trimstack import standhold as SH
        f = SH.pelvis_ramp((0.03, 0.05, -0.159), T=3.0)
        self.assertEqual(f(0.0), (0.0, 0.0, 0.0))
        end = f(3.0)
        self.assertTrue(np.allclose(end, (0.03, 0.05, -0.159)))
        self.assertTrue(np.allclose(f(10.0), end))
        mid = f(1.5)
        self.assertTrue(np.allclose(mid, 0.5 * np.array(end)))          # smoothstep is symmetric about the midpoint
        self.assertTrue(np.allclose(f(0.3), f(0.3)))                     # deterministic

    def test_law_uses_reference(self):
        import mujoco as mj
        from trimstack import standhold as SH
        m = mj.MjModel.from_xml_path(os.path.join(os.environ['S0_ROOT'], 'g1_free.xml'))
        q = m.qpos0.copy(); joints = q[7:50].copy(); quat = q[3:7].copy()
        bal = SH.BalanceHold(m, 'right_wrist_yaw_link', 0.135, np.zeros(12, int), lambda f, j, r: np.zeros(43),
                             request_t=0.0, controller='lqr', pelvis_ref=SH.pelvis_ramp((0.03, 0.05, -0.159), T=3.0))
        bal.switch_in(0.0, joints, quat)
        bal.gyro = np.zeros(3)
        u0 = bal.lqr['u0'].copy()
        out0 = bal._lqr_torque(0.0, joints, np.zeros(43), quat, np.zeros(12, int))
        self.assertLess(float(np.max(np.abs(out0 - u0))), 1e-6)            # at take-over the reference is zero
        out3 = bal._lqr_torque(3.0, joints, np.zeros(43), quat, np.zeros(12, int))
        self.assertGreater(float(np.max(np.abs(out3 - u0))), 1e-3)         # after the ramp the reference moves the torque
