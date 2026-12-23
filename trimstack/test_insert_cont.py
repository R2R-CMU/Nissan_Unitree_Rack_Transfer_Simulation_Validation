"""Unit tests for insert_cont (no simulator): path file checks, interpolation, legs_quiet, take-over and blend,
deadline and tilt failures. Run: TRIM_ROOT=<workcell root> python -B -I trimstack/test_insert_cont.py"""
import json
import os, sys, tempfile
import numpy as np
from scipy.spatial.transform import Rotation as Rot
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
from trimstack import insert_cont as IC  # noqa: E402

from trimstack.standlqr import ankle_rel  # noqa: E402

_SKIPS = []


def _skip(*a):
    """A skipped test prints SKIP (never PASS) and is recorded so the main loop does not count it."""
    _SKIPS.append(a); print(*a)


class _Named:
    def __init__(self, idx):
        self.id = idx
        self.qposadr = np.array([idx - 1 + 7])


class FakeModel:
    def __init__(self):
        self.names = {n: i + 1 for i, n in enumerate(IC.PATH_JOINTS)}
    def actuator(self, n):
        return _Named(self.names[n])
    def joint(self, n):
        return _Named(self.names[n])


class StubBal:
    def __init__(self, tau=None):
        self.tau = np.zeros(12) if tau is None else np.asarray(tau, float)
        self.switched = None
        self.gyro = np.zeros(3)
        self.calls = 0
        self.log = []
    def switch_in(self, t, joints, imu_quat):
        self.switched = t
    def torque(self, t, joints, rates, imu_quat, ids):
        self.calls += 1
        return self.tau


def write_path(fn, names=IC.PATH_JOINTS, n=20, dur=2.0, shape=None):
    t = np.linspace(0, dur, n)
    q = np.zeros((n, 8)); q[:, 0] = 0.1 * t
    np.savez(fn, t=t, q=q if shape is None else np.zeros(shape), joint_names=np.array(names))


def make(bal, fn=None, feet=None, hold_s=0.5, leg_lim=1e3):
    return IC.Continuation(fn, FakeModel(), np.arange(12), lambda t, j, q: bal, arm_gain=(np.ones(8), np.ones(8)),
                           arm_lim=np.full(8, 1e3), leg_lim=np.full(12, leg_lim),
                           feet=feet or (lambda j, q: np.zeros(3)), log=lambda *a: None, hold_s=hold_s)


def test_path_checks():
    with tempfile.TemporaryDirectory() as d:
        ok = os.path.join(d, 'ok.npz'); write_path(ok); t, q = IC.load_path(ok); assert q.shape == (20, 8)
        n = 20; t2 = np.linspace(0, 2, n); q2 = np.arange(n * 8, dtype=float).reshape(n, 8)
        perm = os.path.join(d, 'perm.npz')
        np.savez(perm, t=t2, q=q2, joint_names=np.array(tuple(reversed(IC.PATH_JOINTS))))
        _, qm = IC.load_path(perm)
        assert np.array_equal(qm, q2[:, ::-1]), 'columns must be mapped by name, not by position'
        miss = os.path.join(d, 'miss.npz')
        np.savez(miss, t=t2, q=q2[:, :7], joint_names=np.array(IC.PATH_JOINTS[:7]))
        try: IC.load_path(miss); raise AssertionError('missing joint accepted')
        except ValueError as e: assert 'path joint_names' in str(e)
        shp = os.path.join(d, 'shape.npz'); write_path(shp, shape=(20, 7))
        try: IC.load_path(shp); raise AssertionError('bad shape accepted')
        except ValueError: pass


def test_legs_quiet_rule():
    assert IC.legs_quiet(0.2, 0.1, 0.001)
    assert not IC.legs_quiet(0.3, 0.1, 0.001)        # leg rate over the limit
    assert not IC.legs_quiet(0.2, 0.2, 0.001)        # gyro over the limit
    assert not IC.legs_quiet(0.2, 0.1, 0.004)        # feet moved 4 mm
    assert not IC.legs_quiet(None, 0.1, 0.001)       # window not full


def test_path_ref_holds_end_and_interpolates():
    t = np.array([0.0, 1.0, 2.0]); q = np.array([[0.0] * 8, [1.0] * 8, [2.0] * 8])
    qr, qd = IC.path_ref(t, q, 0.5)
    assert np.allclose(qr, 0.5) and np.allclose(qd, 1.0)
    qr, qd = IC.path_ref(t, q, 5.0)
    assert np.allclose(qr, 2.0) and np.allclose(qd, 0.0)


def test_take_over_once_quiet_and_first_torque_equals_applied():
    applied = np.linspace(-3, 3, 12)
    bal = StubBal(tau=np.full(12, 9.0))
    c = make(bal, hold_s=1.0)
    j = np.zeros(43); r = np.zeros(43); g = np.zeros(3); imu = np.array([1., 0, 0, 0])
    out = None
    for k in range(0, 400):                           # 0.4 s of quiet after leg end at t = 1.0
        out = c.update(1.0 + 0.001 * k, j, r, g, imu, True, applied)
        if c.state == 'cont':
            break
    assert c.state == 'cont' and bal.switched is not None and bal.switched >= 1.0 + 0.95 * IC.REST_WIN_S - 1e-9, bal.switched
    first = c.update(bal.switched, j, r, g, imu, True, applied)[0]
    assert np.allclose(first, applied), 'first output must equal the applied torque'
    assert np.allclose(c.first_step['applied'], np.round(applied, 3))
    for k in range(1, 800):                     # up to 0.8 s: past the 0.5 s blend, before the 1 s hold-only end
        legs = c.update(bal.switched + 0.001 * k, j, r, g, imu, True, applied)[0]
    assert np.allclose(legs, 9.0, atol=1e-9), 'after the blend the legs are the balance torque'


def test_balance_called_once_per_tick():
    bal = StubBal(tau=np.zeros(12))
    c = make(bal)
    j = np.zeros(43); r = np.zeros(43); g = np.zeros(3); imu = np.array([1., 0, 0, 0])
    for k in range(0, 500):
        c.update(1.0 + 0.001 * k, j, r, g, imu, True, np.zeros(12))
    ticks_in_cont = len([row for row in c.rows])
    assert bal.calls == ticks_in_cont, (bal.calls, ticks_in_cont)


def test_deadline_fails_when_never_quiet():
    bal = StubBal()
    c = make(bal)
    j = np.zeros(43); r = np.zeros(43); r[:12] = 1.0; g = np.zeros(3); imu = np.array([1., 0, 0, 0])   # legs moving
    for k in range(0, 3500):
        out = c.update(1.0 + 0.001 * k, j, r, g, imu, True, np.zeros(12))
        if out[2]:
            break
    assert out[2].startswith('FAILED: legs_quiet not met'), out[2]
    assert bal.switched is None


def test_tilt_fails_the_run():
    bal = StubBal(tau=np.zeros(12))
    c = make(bal)
    j = np.zeros(43); r = np.zeros(43); g = np.zeros(3); imu = np.array([1., 0, 0, 0])
    for k in range(0, 400):
        c.update(1.0 + 0.001 * k, j, r, g, imu, True, np.zeros(12))
        if c.state == 'cont':
            break
    lean = np.array([np.cos(0.2), np.sin(0.2), 0, 0])          # 0.4 rad about x: over the tilt limit
    out = c.update(2.0, j, r, g, lean, True, np.zeros(12))
    assert out[2].startswith('FAILED: pelvis tilt'), out[2]


def test_hold_only_run_gives_legs_and_no_arm():
    bal = StubBal(tau=np.full(12, 4.0))
    c = make(bal, fn=None, hold_s=0.5)
    j = np.zeros(43); r = np.zeros(43); g = np.zeros(3); imu = np.array([1., 0, 0, 0])
    legs = None; reason = ''
    for k in range(0, 1500):
        legs, arm, reason = c.update(1.0 + 0.001 * k, j, r, g, imu, True, np.zeros(12))
        if reason:
            break
    assert arm is None and reason.startswith('insert continuation complete'), reason


def test_real_model_gains_and_limits():
    root = os.environ.get('TRIM_ROOT')
    if not root:
        _skip('SKIP test_real_model_gains_and_limits (TRIM_ROOT unset)'); return
    import mujoco as mj
    m = mj.MjModel.from_xml_path(os.path.join(root, 'g1_free.xml'))
    class Arm: pass
    arm = Arm(); arm.kp = np.arange(m.nu, dtype=float) + 1; arm.kd = arm.kp * 10; arm.limit = np.arange(m.nu, dtype=float) + 100
    kp, kd, lim = IC.arm_gains(m, arm)
    for k, n in enumerate(IC.PATH_JOINTS):
        aid = m.actuator(n).id
        assert kp[k] == arm.kp[aid] and kd[k] == arm.kd[aid] and lim[k] == arm.limit[aid], n
    legs = [m.actuator(n).id for n in ('left_hip_pitch_joint', 'right_ankle_roll_joint')]
    ll = IC.leg_limits(m, legs)
    assert np.all(ll > 0) and np.allclose(ll, [m.jnt_actfrcrange[m.actuator_trnid[i, 0], 1] for i in legs])
    f = IC.feet_fn(m)
    z = np.zeros(43)
    assert np.linalg.norm(f(z, np.array([1.0, 0, 0, 0]))) > 0.1, "ankles should be apart"
    # a pelvis sway (rotation of the IMU attitude) leaves the foot distance unchanged: it is measured in the IMU frame
    q_sway = np.array([np.cos(0.1), np.sin(0.1), 0, 0])
    d0 = np.linalg.norm(f(z, np.array([1.0, 0, 0, 0]))); d1 = np.linalg.norm(f(z, q_sway))
    assert abs(d0 - d1) < 1e-9, (d0, d1)


def test_tilt_is_relative_to_reference_and_active_before_takeover():
    # reference lean 6 deg (later target roll): only changes beyond 0.26 rad from the reference count
    ref = np.array([np.cos(0.05), np.sin(0.05), 0, 0])          # 0.1 rad about x
    assert IC.tilt_rad(ref, ref) < 1e-9
    small = np.array([np.cos(0.05 + 0.1), np.sin(0.05 + 0.1), 0, 0])
    assert IC.tilt_rad(small, ref) < IC.TILT_FAIL_RAD
    big = np.array([np.cos(0.05 + 0.35), np.sin(0.05 + 0.35), 0, 0])
    assert IC.tilt_rad(big, ref) > IC.TILT_FAIL_RAD
    bal = StubBal()
    c = make(bal)
    j = np.zeros(43); r = np.zeros(43); g = np.zeros(3)
    c.update(1.0, j, r, g, ref, True, np.zeros(12))             # leg done: reference taken here, before take-over
    out = c.update(1.1, j, r, g, big, True, np.zeros(12))
    assert out[2].startswith('FAILED: pelvis tilt'), out[2]


def test_fail_ends_once_and_writes_reason():
    bal = StubBal()
    c = make(bal)
    c.fail('FAILED: test exit')
    assert c.state == 'done' and c.reason == 'FAILED: test exit'
    c.fail('other')
    assert c.reason == 'FAILED: test exit'



def test_nobackup_plan_flag_off_unchanged_and_flag_on_last_stand_5s():
    from trimstack import carry as CR
    off = CR.nobackup_legs([-0.4], 10.0, 0.02, 0.04, 0.4, last_stand=2.0)
    assert off == [('stand', 2.0), ('lat_hold', -0.4, 10.0, 0.06, 0.4), ('stand', 2.0)], off
    on = CR.nobackup_legs([-0.4, -0.6], 10.0, 0.02, 0.04, 0.4, last_stand=30.0)
    assert [a[0] for a in on] == ['stand', 'lat_hold', 'stand', 'lat_hold', 'stand']
    assert on[2][1] == 2.0 and on[-1][1] == 30.0, on
    assert on[-1][1] > 3.0, 'the final stand must outlast the 3 s take-over deadline'


def _real_model():
    root = os.environ.get('TRIM_ROOT')
    if not root:
        return None
    import mujoco as mj
    return mj.MjModel.from_xml_path(os.path.join(root, 'g1_free.xml'))


def _move_cont(m, table_law, switch_t=0.0, disp=(0.0, 0.0, 0.0)):
    class Arm: pass
    arm = Arm(); arm.kp = np.ones(m.nu); arm.kd = np.ones(m.nu); arm.limit = np.full(m.nu, 1e3)
    kp, kd, lim = IC.arm_gains(m, arm)
    leg_ids = np.array([int(m.actuator(n).id) for n in ('left_hip_pitch_joint',)] + [0] * 11)
    # expected attitude lag of the table (coordinator's linear prediction, 2026-12-23; the table file will carry this curve)
    lag_t = np.array([0.0, 0.75, 1.0, 1.5, 2.0, 3.0, 4.0]); lag_deg = np.array([0.0, 3.07, 3.23, 2.83, 1.92, 0.72, 0.53])
    move = dict(table_law=table_law, table_sha256='test', switch_t=switch_t, expect_disp=np.asarray(disp, float), part_kg=0.135,
                lag_t=lag_t, lag_deg=lag_deg,
                wrist_id=m.body('right_wrist_yaw_link').id,
                arm_dofs=np.array([m.joint(n).dofadr[0] for n in IC.PATH_JOINTS]))
    bal = StubBal(np.full(12, 2.0))
    return IC.Continuation(None, m, leg_ids, lambda t, j, q: bal, (kp, kd), lim, np.full(12, 1e3), IC.feet_fn(m),
                           log=lambda *a: None, hold_s=5.0, move=move), bal


def test_arm_part_weight_enters_feedforward_through_wrist_jacobian():
    m = _real_model()
    if m is None:
        _skip('SKIP test_arm_part_weight_enters_feedforward_through_wrist_jacobian (TRIM_ROOT unset)'); return
    import mujoco as mj
    c, _ = _move_cont(m, lambda: None)
    q = np.zeros(43)
    c.arm_q_ref = np.zeros(8)
    quat = np.array([1.0, 0, 0, 0])
    with_part = c._arm_hold(q, np.zeros(43), quat)
    c.move['part_kg'] = 0.0
    no_part = c._arm_hold(q, np.zeros(43), quat)
    c.move['part_kg'] = 0.135
    d = mj.MjData(m); d.qpos[3:7] = quat; d.qpos[7:50] = q; mj.mj_kinematics(m, d); mj.mj_comPos(m, d)
    jacp = np.zeros((3, m.nv)); mj.mj_jacBody(m, d, jacp, None, c.move['wrist_id'])   # point-mass convention of standlqr.part_generalized
    expect = jacp[:, c.move['arm_dofs']].T @ np.array([0.0, 0.0, 0.135 * 9.81])
    assert np.allclose(with_part - no_part, expect, atol=1e-9), (with_part - no_part, expect)
    assert np.abs(expect).max() > 1e-3, 'the part weight must move the arm torque'


def test_refused_switch_keeps_hold_law_and_logs_reason():
    m = _real_model()
    if m is None:
        _skip('SKIP test_refused_switch_keeps_hold_law_and_logs_reason (TRIM_ROOT unset)'); return
    class Refuse:
        def start(self, *a, **k):
            raise RuntimeError('take-over check failed: joints differ by 0.0200 rad (limit 0.0050)')
    c, bal = _move_cont(m, Refuse(), switch_t=1.0)
    j = np.zeros(43); r = np.zeros(43); g = np.zeros(3); qz = np.array([1.0, 0, 0, 0])
    legs = np.zeros(12); arm = None
    for k in range(0, 1500):                       # 1 ms ticks: take-over, then the switch is due at 1.0 s and refused
        t = 1.0 + k * 0.001
        out_legs, arm, reason = c.update(t, j, r, g, qz, True, legs, None)
        legs = out_legs if out_legs is not None else legs
    assert c.state == 'cont' and c.move_state == 'refused' and 'joints differ' in c.move_reason, (c.state, c.move_state, c.move_reason)
    assert np.allclose(legs, bal.tau), 'after a refusal the legs are the hold law'
    assert arm is None, 'after a refusal the arm is not commanded (run 1 behaviour)'


def _anchor(c, joints, quat):
    q = np.asarray(joints, float)
    R0 = Rot.from_quat([quat[1], quat[2], quat[3], quat[0]])
    return (ankle_rel(c.m, c.qadr_legs, q[c.qadr_legs - 7]), R0)


def test_pelvis_gap_refuses_planted_five_mm_error():
    m = _real_model()
    if m is None:
        _skip('SKIP test_pelvis_gap_refuses_planted_five_mm_error (TRIM_ROOT unset)'); return
    c, _ = _move_cont(m, None, disp=(0.0, 0.0, 0.0))
    j = np.zeros(43); qz = np.array([1.0, 0, 0, 0])
    c.anchor = _anchor(c, j, qz)                  # what the take-over tick stores (same formula as Continuation.update)
    gap_ok, _ = c.pelvis_gap(1.6, j, qz)
    gap_planted, _ = c.pelvis_gap(1.6, j, qz, extra_disp=[0.005, 0.0, 0.0])
    assert gap_ok < 0.002, gap_ok
    assert gap_planted > 0.002, gap_planted      # refused: 5 mm planted error against the 2 mm limit


def test_recorded_run1_state_at_switch_accepted_and_planted_error_refused():
    m = _real_model()
    traj = os.environ.get('TRIM_RUN1_TRAJ')
    expect = os.environ.get('TRIM_RUN1_EXPECT_DISP')
    if m is None or not traj or not os.path.exists(traj) or not expect:
        _skip('SKIP test_recorded_run1_state_at_switch_accepted_and_planted_error_refused (TRIM_RUN1_TRAJ / TRIM_RUN1_EXPECT_DISP unset)'); return
    z = np.load(traj, allow_pickle=True)
    t, qp = z['time'], z['qpos']
    row = lambda ts: int(np.argmin(np.abs(t - ts)))
    a, b = row(27.645), row(35.0)
    c, _ = _move_cont(m, None, disp=json.load(open(expect)))
    c.anchor = _anchor(c, qp[a, 7:50], qp[a, 3:7])     # the take-over tick of run 1 (27.645 s)
    gap_ok, _ = c.pelvis_gap(float(t[b]), qp[b, 7:50], qp[b, 3:7])
    gap_planted, _ = c.pelvis_gap(float(t[b]), qp[b, 7:50], qp[b, 3:7], extra_disp=[0.005, 0.0, 0.0])
    assert gap_ok < 0.002, ('recorded state should be accepted', gap_ok)
    assert gap_planted > 0.002, ('planted 5 mm should be refused', gap_planted)


def test_real_table_law_steps_on_recorded_state_at_switch():
    m = _real_model()
    traj = os.environ.get('TRIM_RUN1_TRAJ')
    table = os.environ.get('TRIM_RUN2_TABLE')
    if m is None or not traj or not os.path.exists(traj) or not table or not os.path.exists(table):
        _skip('SKIP test_real_table_law_steps_on_recorded_state_at_switch (TRIM_RUN1_TRAJ / TRIM_RUN2_TABLE unset)'); return
    import trimstack.tablelaw as TL
    z = np.load(traj, allow_pickle=True)
    t, qp = z['time'], z['qpos']
    b = int(np.argmin(np.abs(t - 35.0)))
    law = TL.TableLaw(m, table, m.body('right_wrist_yaw_link').id, 0.135)       # the carry passes the body id
    law.start(float(t[b]), qp[b, 7:50], qp[b, 3:7], u_prev=np.zeros(12), blend_s=0.5, expect=True)
    tau = None
    for k in range(0, 300):                                                    # 300 ticks of the table law, no IndexError
        tau = law.step(float(t[b]) + 0.001 * k, qp[b, 7:50], np.zeros(43), qp[b, 3:7], np.zeros(3))
    assert np.all(np.isfinite(tau)), 'table torque must be finite'


class _StubLaw:
    """Table law stand-in: finite input gives a fixed torque; non-finite input raises LawInputError (as tablelaw.step)."""
    def __init__(self):
        self.lastz = np.zeros(6)
    def start(self, *a, **k):
        return None
    def step(self, t, joints, rates, imu_quat, gyro, t_ref=None):
        from trimstack.tablelaw import LawInputError
        if not (np.all(np.isfinite(joints)) and np.all(np.isfinite(rates)) and np.all(np.isfinite(imu_quat))):
            raise LawInputError('non-finite joints at t=%.3f' % float(t))
        return np.full(12, 1.0)


def test_nan_after_switch_uses_last_finite_then_ends_run_with_reason():
    m = _real_model()
    if m is None:
        _skip('SKIP test_nan_after_switch_uses_last_finite_then_ends_run_with_reason (TRIM_ROOT unset)'); return
    c, bal = _move_cont(m, _StubLaw(), switch_t=1.0)
    j = np.zeros(43); r = np.zeros(43); g = np.zeros(3); qz = np.array([1.0, 0, 0, 0])
    legs = np.zeros(12); arm = None
    for k in range(0, 1500):
        t = 1.0 + k * 0.001
        out_legs, arm, reason = c.update(t, j, r, g, qz, True, legs, arm)
        legs = out_legs if out_legs is not None else legs
        if c.move_state == 'table':
            break
    assert c.move_state == 'table', c.move_state
    for k in range(100):
        out_legs, arm, reason = c.update(2.0 + k * 0.001, j, r, g, qz, True, legs, arm)
        legs = out_legs if out_legs is not None else legs
    jn = np.full(43, np.nan)
    for k in range(20):                                    # non-finite, at most 20 ticks: last finite values, the table goes on
        out_legs, arm, reason = c.update(2.1 + k * 0.001, jn, r, g, qz, True, legs, arm)
        assert c.state == 'cont' and np.all(np.isfinite(out_legs)) and np.all(np.isfinite(arm)), k
        legs = out_legs
    out_legs, arm, reason = c.update(2.121, jn, r, g, qz, True, legs, arm)
    assert c.state == 'done' and reason.startswith('FAILED: non-finite'), (c.state, reason)
    assert np.allclose(out_legs, legs) and np.allclose(arm, arm), 'the last torques are kept at the end'


def test_pressure_trigger_freezes_on_run2_recorded_sensors_before_1p9_s_after_switch():
    """Move monitor (S0-15 point 1 and 2): on run 2's recorded 1 kHz sensors and applied commands (bus), the pressure-point trigger
    freezes the reference before 1.9 s after the switch. IMU attitude from the trajectory truth (approximation)."""
    m = _real_model()
    traj = os.environ.get('TRIM_RUN2_TRAJ'); table = os.environ.get('TRIM_RUN2_TABLE'); expect = os.environ.get('TRIM_RUN2_EXPECT_DISP')
    if m is None or not traj or not os.path.exists(traj) or not table or not expect:
        _skip('SKIP test_pressure_trigger_freezes_on_run2_recorded_sensors_before_1p9_s_after_switch (TRIM_RUN2_TRAJ / TRIM_RUN2_TABLE / TRIM_RUN2_EXPECT_DISP unset)'); return
    bus = os.path.join(os.path.dirname(traj), 'bus.npz')
    assert os.path.exists(bus), 'run 2 bus.npz is needed next to the trajectory'
    import trimstack.tablelaw as TL
    z = np.load(traj, allow_pickle=True); t, qp = z['time'], z['qpos']
    zb = np.load(bus); S, C = zb['sensors'], zb['ctrl']
    law = TL.TableLaw(m, table, m.body('right_wrist_yaw_link').id, 0.135)
    c, _ = _move_cont(m, law, switch_t=35.0, disp=json.load(open(expect)))
    a = int(np.argmin(np.abs(t - 27.645)))
    c.anchor = _anchor(c, qp[a, 7:50], qp[a, 3:7])                  # the run's take-over tick (27.645 s)
    for k in range(35000, 37000):
        tk = k * 0.001
        j = int(np.argmin(np.abs(t - tk)))
        c._move_step(tk, S[k, :43], S[k, 43:86], S[k, 86:89], qp[j, 3:7], C[k - 1][:12], None, np.zeros(12))
        if any(e.get('event') == 'freeze_reference' for e in c.move_log):
            break
    trips = [e for e in c.move_log if e.get('event') == 'freeze_reference']
    assert trips, 'the pressure trigger must freeze the reference on the run 2 sensors'
    elapsed = trips[0]['t'] - 35.0
    assert 'pressure point' in trips[0]['reason'], trips[0]['reason']
    assert elapsed < 1.9, ('freeze after the switch (s)', elapsed, trips[0]['reason'])


def test_nonfinite_before_switch_uses_last_finite_then_ends_with_reason():
    m = _real_model()
    if m is None:
        _skip('SKIP test_nonfinite_before_switch_uses_last_finite_then_ends_with_reason (TRIM_ROOT unset)'); return
    c, bal = _move_cont(m, _StubLaw(), switch_t=1000.0)          # no switch in this test: the hold law only
    j = np.zeros(43); r = np.zeros(43); g = np.zeros(3); qz = np.array([1.0, 0, 0, 0])
    legs = np.zeros(12); arm = None
    for k in range(0, 1500):
        out_legs, arm, reason = c.update(1.0 + k * 0.001, j, r, g, qz, True, legs, arm)
        legs = out_legs if out_legs is not None else legs
        if c.state == 'cont':
            break
    jn = np.full(43, np.nan)
    for k in range(20):                                  # 20 non-finite ticks: last finite values, no exception
        t = 3.0 + k * 0.001
        out_legs, arm, reason = c.update(t, jn, r, g, qz, True, legs, arm)
        assert c.state == 'cont' and out_legs is not None and np.all(np.isfinite(out_legs)), (k, c.state)
        legs = out_legs
    out_legs, arm, reason = c.update(3.021, jn, r, g, qz, True, legs, arm)     # the 21st: the run ends
    assert c.state == 'done' and reason.startswith('FAILED: non-finite'), (c.state, reason)
    assert np.allclose(out_legs, legs), 'the last torque is kept at the end'


def test_blend_runs_on_real_time_while_the_reference_is_frozen():
    m = _real_model(); table = os.environ.get('TRIM_RUN2_TABLE'); traj = os.environ.get('TRIM_RUN1_TRAJ')
    if m is None or not table or not traj or not os.path.exists(traj):
        _skip('SKIP test_blend_runs_on_real_time_while_the_reference_is_frozen (TRIM_RUN2_TABLE / TRIM_RUN1_TRAJ unset)'); return
    import trimstack.tablelaw as TL
    z = np.load(traj, allow_pickle=True); t, qp = z['time'], z['qpos']
    b = int(np.argmin(np.abs(t - 35.0)))
    j, qi = qp[b, 7:50], qp[b, 3:7]
    A = TL.TableLaw(m, table, m.body('right_wrist_yaw_link').id, 0.135)
    B = TL.TableLaw(m, table, m.body('right_wrist_yaw_link').id, 0.135)
    A.start(35.0, j, qi, u_prev=np.full(12, 5.0), blend_s=0.5, expect=True)
    B.start(35.0, j, qi, u_prev=None, blend_s=0.5, expect=True)
    tA = A.step(35.2, j, np.zeros(43), qi, np.zeros(3), t_ref=35.0)
    tB = B.step(35.2, j, np.zeros(43), qi, np.zeros(3), t_ref=35.0)
    assert np.abs(tA - tB).max() > 0.5, 'the blend is active at 0.2 s'
    tA2 = A.step(36.0, j, np.zeros(43), qi, np.zeros(3), t_ref=35.0)
    tB2 = B.step(36.0, j, np.zeros(43), qi, np.zeros(3), t_ref=35.0)
    assert np.abs(tA2 - tB2).max() < 1e-6, ('blend must end on real time although the reference is frozen', np.abs(tA2 - tB2).max())



class _AlwaysFlatGate:
    """Test stub for the feet-flat take-over gate (the walk's own gate is tested in test_foot_flat.py)."""
    def __init__(self, model=None):
        pass

    def flat(self, joints, imu_quat):
        return True, {'tilt_left_deg': 0.0, 'tilt_right_deg': 0.0, 'between_deg': 0.0, 'dz_mm': 0.0}


if __name__ == '__main__':
    import trimstack.foot_flat as _FF  # noqa: E402
    _FF.FootFlat = _AlwaysFlatGate   # the take-over gate is stubbed for these script tests only

    for f in [test_path_checks, test_legs_quiet_rule, test_path_ref_holds_end_and_interpolates,
              test_take_over_once_quiet_and_first_torque_equals_applied, test_balance_called_once_per_tick,
              test_deadline_fails_when_never_quiet, test_tilt_fails_the_run, test_hold_only_run_gives_legs_and_no_arm,
              test_real_model_gains_and_limits, test_tilt_is_relative_to_reference_and_active_before_takeover,
              test_fail_ends_once_and_writes_reason, test_nobackup_plan_flag_off_unchanged_and_flag_on_last_stand_5s,
              test_arm_part_weight_enters_feedforward_through_wrist_jacobian, test_refused_switch_keeps_hold_law_and_logs_reason,
              test_pelvis_gap_refuses_planted_five_mm_error, test_recorded_run1_state_at_switch_accepted_and_planted_error_refused,
              test_real_table_law_steps_on_recorded_state_at_switch,
              test_nan_after_switch_uses_last_finite_then_ends_run_with_reason, test_pressure_trigger_freezes_on_run2_recorded_sensors_before_1p9_s_after_switch,
              test_nonfinite_before_switch_uses_last_finite_then_ends_with_reason, test_blend_runs_on_real_time_while_the_reference_is_frozen]:
        n0 = len(_SKIPS); f()
        if len(_SKIPS) == n0:
            print('PASS', f.__name__)
