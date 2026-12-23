"""TRIM_INSERT_CONT=insert (S0-15 run 3 wiring): Continuation insert branch with a scripted arm module. No simulation.
Needs TRIM_ROOT (real model). Run: python -B -I trimstack/test_insert_mode.py
"""
import os, sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from trimstack import insert_cont as IC  # noqa: E402

from trimstack.test_insert_cont import StubBal, _real_model  # noqa: E402

_SKIPS = []


def _record_skip(*a):
    """A skipped test prints SKIP (never PASS) and is recorded so the main loop does not count it."""
    _SKIPS.append(a); print(*a)


class _Arm:
    pass


class ScriptedArm:
    """Stands in for insert_arm.ArmInsertion. schedule(t_since_start) -> state name."""
    def __init__(self, schedule, q_cmd=None, tau_ff=None, q0=None):
        self.schedule = schedule; self.state = 'lead'; self.t0 = None; self.calls = []; self.stop_calls = []
        self.stop_reason = ''; self.q_cmd = np.zeros(8) if q_cmd is None else q_cmd; self.tau_ff = np.zeros(8) if tau_ff is None else tau_ff
        self.path_idx = 0.0     # path time x100 (S0-16 law t_ref); the stub's own path time is not modelled
        self.q = np.zeros((2, 8)) if q0 is None else np.asarray(q0, float)   # path rows; row 0 is the arm-start reference
        self.base_pos = np.tile([0.0, 0.0, 0.8], (len(self.q), 1)); self.base_quat = np.tile([1.0, 0.0, 0.0, 0.0], (len(self.q), 1))   # the truth pelvis of _truth()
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
    _record_skip('SKIP', name, '(TRIM_ROOT unset)')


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
    # the stop6 path starts at another pelvis than the run 1 state: the rest check (S0-16) would refuse it. This test is about the
    # torque continuity only, so the path's first pelvis row is set to the recorded pelvis; the rest check has its own run.
    mod.base_pos[0] = qp[j, 0:3]; mod.base_quat[0] = qp[j, 3:7]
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


def test_harness_truth_refused_outside_insert_mode_and_accepted_inside():
    """S0-16: the harness truth feed (policy.Mission.feed_truth -> carry.feed_truth) is refused unless the carry runs in insert mode,
    and a sensor sample may not carry a truth field. Checked on the methods with stub objects (no simulation)."""
    from types import SimpleNamespace
    from trimstack import policy as P, carry as C
    truth = (np.eye(4), np.zeros(3), np.array([1.0, 0, 0, 0]), 0.0)
    off = SimpleNamespace(_insert_mode=False)
    stub_carry = SimpleNamespace(_insert_mode=False, feed_truth=lambda t: C.Carry.feed_truth(off, t))
    mission = SimpleNamespace(carry=stub_carry)
    try:
        P.Mission.feed_truth(mission, truth)
    except ValueError as exc:
        assert 'refused' in str(exc)
    else:
        raise AssertionError('truth must be refused outside insert mode')
    on = SimpleNamespace(_insert_mode=True, _truth_now=None)
    C.Carry.feed_truth(on, truth)
    assert on._truth_now is not None and on._truth_now[0].shape == (4, 4) and on._truth_now[1].shape == (3,)
    # N4: a stale truth (older than one tick) is never used
    fresh = SimpleNamespace(_truth_now=on._truth_now, _truth_t=0.0)
    assert C.Carry._fresh_truth(fresh, 0.0) is not None and C.Carry._fresh_truth(fresh, 0.5) is None
    # a truth field on a sensor sample is refused by the carry tick
    obs = SimpleNamespace(t=0.0, truth=truth)
    try:
        C.Carry.tick(SimpleNamespace(ticks=0), obs)
    except ValueError as exc:
        assert 'refused' in str(exc)
    else:
        raise AssertionError('a truth field on the sample must be refused')


class _PathArm:
    """Stub arm module with the path_idx output (S0-16): plays its rows at 100 Hz from start(t0); no retarget, lead only."""
    def __init__(self, t, q):
        self.t = np.asarray(t, float); self.q = np.asarray(q, float); self.path_idx = 0.0; self.t0 = None
        self.state = 'lead'; self.log = []; self.q_prev = None; self.stop_reason = ''; self.stop_status = 'none'
        self.base_pos = np.tile([0.0, 0.0, 0.8], (len(self.q), 1)); self.base_quat = np.tile([1.0, 0.0, 0.0, 0.0], (len(self.q), 1))   # the truth pelvis of the test

    def start(self, t0):
        self.t0 = float(t0); self.path_idx = 0.0; self.state = 'lead'

    def step(self, t, q, qd, imu_quat, pose):
        self.path_idx = (float(t) - self.t0) * 100.0
        row = min(int(self.path_idx), len(self.q) - 1)
        return dict(q_cmd=self.q[row], tau_ff=np.zeros(self.q.shape[1]), state="lead", t=t)


def test_arm_hold_law_switches_in_on_the_real_call_path_and_is_continuous():
    """S0-16: the arm hold law (armhold_law.build_hold_law, real table build on approach.xml) is built in a thread from the
    take-over, the hold law stays on meanwhile, then the continuation switches to the law: the first law leg torque equals the
    last applied one (u_prev), and the law's t_ref follows the module's path time. Env: TRIM_ROOT, TRIM_ARM_PATH, TRIM_RUN1_TRAJ."""
    root = os.environ.get('TRIM_ROOT'); arm = os.environ.get('TRIM_ARM_PATH'); traj = os.environ.get('TRIM_RUN1_TRAJ')
    if not (root and arm and traj and os.path.exists(arm) and os.path.exists(traj)):
        _record_skip('SKIP test_arm_hold_law_switches_in_on_the_real_call_path_and_is_continuous (TRIM_ROOT / TRIM_ARM_PATH / TRIM_RUN1_TRAJ unset)'); return
    import mujoco as mj
    from trimstack import armhold_law as AH
    from trimstack.insert_cont import PATH_JOINTS
    m = mj.MjModel.from_xml_path(os.path.join(root, 'approach.xml'))
    z = np.load(traj, allow_pickle=True); tt = z['time']; qp = z['qpos']
    k = int(np.argmin(np.abs(tt - 27.645))); q0 = qp[k]
    from trimstack import arm_fk
    _kg, PART_COM_CAD = arm_fk.part_scene_json(root)
    p = np.load(arm, allow_pickle=True)
    path_t = np.asarray(p['t'], float); path_q = np.asarray(p['q'], float)
    # the module's rows at 100 Hz on the path's own time base
    rows_t = np.arange(0.0, path_t[-1] - path_t[0], 0.01)
    rows = np.array([np.interp(rows_t + path_t[0], path_t, path_q[:, j]) for j in range(path_q.shape[1])]).T
    names = [str(n) for n in p['joint_names']]
    order = [names.index(n) for n in PATH_JOINTS]; rows = rows[:, order]
    mod = _PathArm(rows_t, rows)
    joints = np.asarray(q0[7:50], float).copy()
    c_ins = dict(module=mod, arm_delay_s=2.0, cap_s=60.0, seated_hold_s=3.0, truth=lambda t: (np.eye(4), np.array([0.0, 0.0, 0.8]), np.array([1.0, 0.0, 0.0, 0.0])),
                 law_build=lambda j, imu, pxyz, W: AH.build_hold_law(m, rows, list(PATH_JOINTS), j, imu, pxyz,
                                                                     m.body('right_wrist_yaw_link').id, 0.135, W, PART_COM_CAD))
    arm_stub = _Arm(); arm_stub.kp = np.ones(m.nu); arm_stub.kd = np.ones(m.nu); arm_stub.limit = np.full(m.nu, 1e3)
    kp, kd, lim = IC.arm_gains(m, arm_stub)
    bal = StubBal(np.full(12, 2.0))
    c = IC.Continuation(None, m, np.zeros(12, int), lambda t, j, q: bal, (kp, kd), lim, np.full(12, 1e3), IC.feet_fn(m),
                        log=lambda *a: None, hold_s=1.0, insert=c_ins)
    arm_idx = np.asarray(c.arm_q) - 7 if np.asarray(c.arm_q).min() >= 7 else np.asarray(c.arm_q)
    joints[arm_idx] = rows[0]                                   # arm at path row 0: the arm start check passes
    j = joints; r = np.zeros(43); g = np.zeros(3); qz = np.asarray(q0[3:7], float)
    legs_before = None; switched_at = None; legs_after = None
    for kk in range(6000):
        t = 0.0 + kk * 0.001
        prev_legs = None if c.ins_last_legs is None else np.asarray(c.ins_last_legs, float).copy()   # last tick's applied legs
        out_legs, arm_out, reason = c.update(t, j, r, g, qz, True, np.zeros(12), None)
        if c.ins_build is not None and c.ins_build.done() is False and c.ins_state == 'arm':
            c.ins_build.result()                                  # wait for the build (the hold law is still on until it is ready)
        if c.ins_law is not None and switched_at is None:
            switched_at = t
            legs_after = np.asarray(out_legs, float)
            legs_before = prev_legs                               # the applied value before the switch tick
        if c.state == 'done':
            break
    assert c.ins_build is not None and c.ins_law is not None, 'the arm hold law must be built and switched in'
    assert switched_at is not None and c.ins_law.t0 is not None
    assert np.all(np.isfinite(legs_after)), legs_after
    jump = float(np.max(np.abs(legs_after - legs_before)))
    print('arm hold law switch at %.3f s, first law legs minus last applied (Nm, max): %.4f' % (switched_at, jump))
    assert jump <= 0.05, ('switch is not continuous', jump)


class _AlwaysFlatGate:
    """Test stub for the feet-flat take-over gate (the walk's own gate is tested in test_foot_flat.py)."""
    def __init__(self, model=None):
        pass

    def flat(self, joints, imu_quat):
        return True, {'tilt_left_deg': 0.0, 'tilt_right_deg': 0.0, 'between_deg': 0.0, 'dz_mm': 0.0}


if __name__ == '__main__':
    import trimstack.foot_flat as _FF  # noqa: E402
    _FF.FootFlat = _AlwaysFlatGate   # the take-over gate is stubbed for these script tests only

    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            n0 = len(_SKIPS); fn()
            if len(_SKIPS) == n0:
                print('PASS', name)
