"""Unit tests for insert_cont (no simulator): path file checks, interpolation, legs_quiet, take-over and blend,
deadline and tilt failures. Run: TRIM_ROOT=<workcell root> python -B -I trimstack/test_insert_cont.py"""
import os, sys, tempfile
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
from trimstack import insert_cont as IC  # noqa: E402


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
        print('SKIP test_real_model_gains_and_limits (TRIM_ROOT unset)'); return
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


if __name__ == '__main__':
    for f in [test_path_checks, test_legs_quiet_rule, test_path_ref_holds_end_and_interpolates,
              test_take_over_once_quiet_and_first_torque_equals_applied, test_balance_called_once_per_tick,
              test_deadline_fails_when_never_quiet, test_tilt_fails_the_run, test_hold_only_run_gives_legs_and_no_arm,
              test_real_model_gains_and_limits, test_tilt_is_relative_to_reference_and_active_before_takeover,
              test_fail_ends_once_and_writes_reason, test_nobackup_plan_flag_off_unchanged_and_flag_on_last_stand_5s]:
        f(); print('PASS', f.__name__)
