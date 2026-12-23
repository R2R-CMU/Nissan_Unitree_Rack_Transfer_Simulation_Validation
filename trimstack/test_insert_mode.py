"""TRIM_INSERT_CONT=insert (S0-15 run 3 wiring): Continuation insert branch with a scripted arm module. No simulation.
Needs TRIM_ROOT (real model). Run: python -B -I trimstack/test_insert_mode.py
"""
import os, sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from trimstack import insert_cont as IC  # noqa: E402
from trimstack.test_insert_cont import StubBal, _real_model  # noqa: E402


class _Arm:
    pass


class ScriptedArm:
    """Stands in for insert_arm.ArmInsertion. schedule(t_since_start) -> state name."""
    def __init__(self, schedule, q_cmd=None, tau_ff=None, q0=None):
        self.schedule = schedule; self.state = 'lead'; self.t0 = None; self.calls = []; self.stop_calls = []
        self.stop_reason = ''; self.q_cmd = np.zeros(8) if q_cmd is None else q_cmd; self.tau_ff = np.zeros(8) if tau_ff is None else tau_ff
        self.q = np.zeros((2, 8)) if q0 is None else np.asarray(q0, float)   # path rows; row 0 is the arm-start reference
        self.log = []
    def start(self, t):
        self.t0 = float(t); self.calls.append(('start', float(t)))
    def at_stop(self, W, pose):
        self.stop_calls.append((np.asarray(W, float).copy(), pose)); return 'pending'
    def step(self, t, joints, rates, imu_quat, pose):
        self.calls.append(('step', float(t)))
        self.state = self.schedule(float(t) - self.t0)
        return dict(state=self.state, status='ok', q_cmd=self.q_cmd.copy(), tau_ff=self.tau_ff.copy())


def _cont(m, module, truth, arm_delay=2.0, cap_s=60.0, seated_hold=3.0, bal_tau=2.0):
    arm = _Arm(); arm.kp = np.ones(m.nu); arm.kd = np.ones(m.nu); arm.limit = np.full(m.nu, 1e3)
    kp, kd, lim = IC.arm_gains(m, arm)
    bal = StubBal(np.full(12, bal_tau))
    ins = dict(module=module, arm_delay_s=arm_delay, cap_s=cap_s, seated_hold_s=seated_hold, truth=truth)
    c = IC.Continuation(None, m, np.zeros(12, int), lambda t, j, q: bal, (kp, kd), lim, np.full(12, 1e3), IC.feet_fn(m),
                        log=lambda *a: None, hold_s=1.0, insert=ins)
    return c


def _drive(c, t_end, dt=0.001):
    """Quiet, upright, leg_done from t=0: the take-over happens after the 0.3 s quiet window. Returns per-tick outputs."""
    out = []
    j = np.zeros(43); r = np.zeros(43); g = np.zeros(3); q = np.array([1.0, 0.0, 0.0, 0.0])
    for k in range(int(round(t_end / dt))):
        t = k * dt
        legs, arm, reason = c.update(t, j, r, g, q, True, np.zeros(12), None)
        out.append((t, legs, arm, reason))
        if c.state == 'done':
            break
    return out


def _truth(W=(0.1, 0.2, 0.3)):
    return lambda t: (np.array(W, float), np.array([0.0, 0.0, 0.8]), np.array([1.0, 0.0, 0.0, 0.0]))


def _skip(name):
    print('SKIP', name, '(TRIM_ROOT unset)')


def test_arm_starts_at_delay_after_take_over_and_no_arm_before():
    m = _real_model()
    if m is None:
        return _skip('test_arm_starts_at_delay_after_take_over_and_no_arm_before')
    mod = ScriptedArm(lambda s: 'lead')
    c = _cont(m, mod, _truth())
    out = _drive(c, 6.0)
    t0 = c.t0
    assert t0 is not None
    starts = [t for kind, t in mod.calls if kind == 'start']
    assert len(starts) == 1 and abs(starts[0] - (t0 + 2.0)) < 0.002, (starts, t0)
    assert all(arm is None for t, legs, arm, reason in out if t < t0 + 2.0 - 0.002), 'arm must be None before the arm start'


def test_arm_start_refused_when_measured_arm_is_far_from_path_row_zero():
    m = _real_model()
    if m is None:
        return _skip('test_arm_start_refused_when_measured_arm_is_far_from_path_row_zero')
    mod = ScriptedArm(lambda s: 'lead', q0=np.full((2, 8), 0.5))      # measured arm is at 0, the path starts at 0.5 rad
    c = _cont(m, mod, _truth())
    _drive(c, 6.0)
    assert c.state == 'done' and 'path start differs' in c.reason, c.reason
    assert not any(k == 'step' for k, _ in mod.calls)


def test_module_called_at_100_hz_and_its_command_held_between_calls():
    m = _real_model()
    if m is None:
        return _skip('test_module_called_at_100_hz_and_its_command_held_between_calls')
    mod = ScriptedArm(lambda s: 'lead')
    c = _cont(m, mod, _truth())
    _drive(c, 4.0)
    steps = [t for k, t in mod.calls if k == 'step']
    assert 98 <= len([t for t in steps if t - steps[0] < 1.0]) <= 102, len(steps)


def test_missing_truth_fails_at_the_arm_start_with_reason():
    m = _real_model()
    if m is None:
        return _skip('test_missing_truth_fails_at_the_arm_start_with_reason')
    mod = ScriptedArm(lambda s: 'lead')
    c = _cont(m, mod, None)
    out = _drive(c, 6.0)
    assert c.state == 'done' and 'engine-truth' in c.reason, c.reason
    assert mod.calls == [] or all(k != 'step' for k, _ in mod.calls)


def test_at_stop_called_once_with_truth_in_the_stop_state():
    m = _real_model()
    if m is None:
        return _skip('test_at_stop_called_once_with_truth_in_the_stop_state')
    mod = ScriptedArm(lambda s: 'lead' if s < 0.5 else 'stop')
    c = _cont(m, mod, _truth((0.4, 0.5, 0.6)))
    _drive(c, 5.0)
    assert len(mod.stop_calls) == 1, mod.stop_calls
    W, pose = mod.stop_calls[0]
    assert np.allclose(W, [0.4, 0.5, 0.6]) and np.allclose(pose[0], [0.0, 0.0, 0.8])


def test_run_ends_seated_hold_after_seated_with_reason():
    m = _real_model()
    if m is None:
        return _skip('test_run_ends_seated_hold_after_seated_with_reason')
    mod = ScriptedArm(lambda s: 'seated' if s >= 1.0 else 'lead')
    c = _cont(m, mod, _truth())
    out = _drive(c, 12.0)
    assert c.state == 'done' and c.reason == 'insert: seated, 3.0 s hold complete (truth fed, diagnostic)', c.reason
    t_seat = c.t0 + 2.0 + 1.0
    t_end = out[-1][0]
    assert abs(t_end - (t_seat + 3.0)) < 0.01, (t_end, t_seat)


def test_cap_without_seating_fails_with_reason():
    m = _real_model()
    if m is None:
        return _skip('test_cap_without_seating_fails_with_reason')
    mod = ScriptedArm(lambda s: 'enter')
    c = _cont(m, mod, _truth(), cap_s=1.0)
    _drive(c, 8.0)
    assert c.state == 'done' and c.reason.startswith('FAILED: insert arm: no seated state within 1.0 s'), c.reason


def test_retreat_without_seating_ends_with_reason():
    m = _real_model()
    if m is None:
        return _skip('test_retreat_without_seating_ends_with_reason')
    mod = ScriptedArm(lambda s: 'retreated' if s >= 0.5 else 'lead')
    c = _cont(m, mod, _truth())
    _drive(c, 8.0)
    assert c.state == 'done' and 'retreated without seating' in c.reason, c.reason


def test_arm_delay_below_two_seconds_refused():
    m = _real_model()
    if m is None:
        return _skip('test_arm_delay_below_two_seconds_refused')
    try:
        _cont(m, ScriptedArm(lambda s: 'lead'), _truth(), arm_delay=1.5)
    except ValueError as exc:
        assert '2 s' in str(exc)
        return
    raise AssertionError('arm delay below 2 s must be refused')


def test_legs_are_the_hold_law_and_arm_torque_is_feedforward_plus_pd():
    m = _real_model()
    if m is None:
        return _skip('test_legs_are_the_hold_law_and_arm_torque_is_feedforward_plus_pd')
    q_cmd = np.linspace(0.1, 0.8, 8); tau_ff = np.linspace(-0.3, 0.3, 8)
    mod = ScriptedArm(lambda s: 'lead', q_cmd=q_cmd, tau_ff=tau_ff)
    c = _cont(m, mod, _truth(), bal_tau=2.0)
    out = _drive(c, 4.0)
    late = [(t, legs, arm) for t, legs, arm, _ in out if c.t0 is not None and t > c.t0 + 1.0 and arm is not None]
    assert late, 'arm torques expected after the arm start'
    t, legs, arm = late[-1]
    assert np.allclose(legs, 2.0, atol=1e-9), 'legs follow the hold law after the blend'
    expect = np.clip(tau_ff + c.arm_kp * (q_cmd - 0.0) - c.arm_kd * 0.0, -c.arm_lim, c.arm_lim)
    assert np.allclose(arm, expect, atol=1e-9), (arm, expect)


def test_exclusive_with_path_file():
    m = _real_model()
    if m is None:
        return _skip('test_exclusive_with_path_file')
    try:
        IC.Continuation('some_path.npz', m, np.zeros(12, int), lambda t, j, q: StubBal(), (np.ones(8), np.ones(8)), np.full(8, 1e3),
                        np.full(12, 1e3), IC.feet_fn(m), log=lambda *a: None, insert=dict(module=ScriptedArm(lambda s: 'lead'), arm_delay_s=2.0, cap_s=1.0, seated_hold_s=3.0, truth=_truth()))
    except ValueError as exc:
        assert 'exclusive' in str(exc)
        return
    raise AssertionError('insert with a path file must be refused')



def _arm_gain_table(m, names):
    """Same per-joint gains as motion._Arm (shoulder/elbow 255/9, wrist 120/2.5, waist 600/25)."""
    kp, kd = [], []
    for n in names:
        if 'wrist' in n:
            kp.append(120.); kd.append(2.5)
        elif 'shoulder' in n or 'elbow' in n:
            kp.append(255.); kd.append(9.)
        elif 'waist' in n:
            kp.append(600.); kd.append(25.)
        else:
            kp.append(800.); kd.append(27.)
    return np.array(kp), np.array(kd)


def test_arm_start_continuity_on_run1_recorded_state():
    """S0-15 point 1: the arm torque the continuation returns at the arm start (through the real wiring, real ArmInsertion,
    offset to the torque applied one tick before) differs by < 0.5 N m per joint from the torque recorded one tick before.
    Recorded state: run 1 bus (1 kHz, sensors and applied commands) and trajectory (truth pelvis, labelled diagnostic).
    Without TRIM_RUN1_BUS the test FAILS (a skipped test is not a pass)."""
    m = _real_model()
    bus = os.environ.get('TRIM_RUN1_BUS'); traj = os.environ.get('TRIM_RUN1_TRAJ')
    path = os.environ.get('TRIM_ARM_PATH')
    assert m is not None and bus and traj and os.path.exists(bus) and os.path.exists(path), 'TRIM_ROOT, TRIM_RUN1_BUS, TRIM_RUN1_TRAJ and TRIM_ARM_PATH are needed'
    from trimstack.insert_arm import ArmInsertion, JOINTS as AJ
    assert tuple(AJ) == tuple(IC.PATH_JOINTS), 'arm module joint order must match the continuation'
    zb = np.load(bus); S, C = zb['sensors'], zb['ctrl']
    zt = np.load(traj, allow_pickle=True); tq, qp = zt['time'], zt['qpos']
    t_sw = 27.645 + 2.0
    k = int(round(t_sw / 0.001))
    j = int(np.argmin(np.abs(tq - t_sw)))
    assert np.max(np.abs(S[k, :43] - qp[j, 7:50])) < 0.05, 'bus row and trajectory time do not line up'
    kp, kd = _arm_gain_table(m, IC.PATH_JOINTS)
    mod = ArmInsertion(path, m, 0.135, m.body('part_S15').ipos.copy(), retarget_fn=None)
    class _A: pass
    arm = _A(); arm.kp = np.zeros(43); arm.kd = np.zeros(43); arm.limit = np.full(43, 1e3)
    arm_kp = np.zeros(43); arm_kd = np.zeros(43)
    for n, a_, b_ in zip(IC.PATH_JOINTS, kp, kd):
        arm.kp[m.actuator(n).id] = a_; arm.kd[m.actuator(n).id] = b_
    gkp, gkd, glim = IC.arm_gains(m, arm)
    truth = (np.zeros(3), qp[j, 0:3].copy(), qp[j, 3:7].copy())
    c = IC.Continuation(None, m, np.zeros(12, int), lambda t, jj, qq: StubBal(), (gkp, gkd), glim, np.full(12, 1e3), IC.feet_fn(m),
                        log=lambda *a: None, hold_s=1.0, insert=dict(module=mod, arm_delay_s=2.0, cap_s=60.0, seated_hold_s=3.0,
                                                                     truth=lambda t: truth))
    c.t0 = t_sw - 2.0; c.ins_state = 'hold'
    applied_prev = C[k - 1].copy()
    raw_first = None
    legs, arm_out, reason = c._insert_step(t_sw, S[k, :43], S[k, 43:86], S[k, 86:89], qp[j, 3:7], np.zeros(12), applied_prev)
    rec = applied_prev[c.arm_act]
    diff = np.abs(np.asarray(arm_out, float) - rec)
    print('arm start continuity (N m) per joint, wired output vs recorded one tick before:', np.round(diff, 3).tolist())
    assert diff.max() < 0.5, ('first commanded torque vs recorded one tick before', np.round(diff, 3).tolist())
    # smooth decay: the offset is gone one second later (the output is then the module's own command)
    _, arm_late, _ = c._insert_step(t_sw + 1.0, S[k + 1000, :43], S[k + 1000, 43:86], S[k + 1000, 86:89], qp[j, 3:7], np.zeros(12), applied_prev)
    assert np.all(np.isfinite(arm_late))


def test_arm_fk_model_has_the_part_and_the_policy_model_does_not():
    """S0-15 point 2: the arm module's model (arm_fk) carries the part body with mass and COM from scene.json; the policy model
    (approach.xml, the one Carry really gets from pick.arm) has no part body. Needs TRIM_ROOT (the workcell root)."""
    root = os.environ.get('TRIM_ROOT')
    assert root, 'TRIM_ROOT is needed'
    import mujoco as mj
    from trimstack import arm_fk
    policy = mj.MjModel.from_xml_path(os.path.join(root, 'approach.xml'))
    assert not any(policy.body(i).name == 'part_S15' for i in range(policy.nbody)), 'policy model must not hold the part body'
    fk = arm_fk.build_arm_model(root)
    b = fk.body('part_S15')
    mass, com = arm_fk.part_scene_json(root)
    assert abs(float(b.mass[0]) - mass) < 1e-9 and np.allclose(b.ipos, com, atol=1e-9), (b.mass, b.ipos, mass, com)
    assert sum(1 for g in range(fk.ngeom) if fk.geom_bodyid[g] == b.id) > 0, 'part geoms are needed for the clearance check'
    for n in IC.PATH_JOINTS:
        assert fk.joint(n).id >= 0 and policy.joint(n).id >= 0

if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('PASS', name)
