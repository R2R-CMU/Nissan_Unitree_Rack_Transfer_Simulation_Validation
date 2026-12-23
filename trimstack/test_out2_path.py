"""S0-16 offline checks on lead_OUT2_stop8.npz (sha 34691493...): (1) the arm module loads it, shift missing = zero, start joints and
pelvis match row 674 (26.96 s) of the reference run; (2) the real call path with the launch environment: design export (TRIM_OUT2_DESIGN,
an exported design_tree), continuation take-over, table build at take-over, switch to the law 2.0 s after the arm start, arm start,
path end. Truth is the reference run's pelvis (trajectory) and the path's W (planned in-hand pose, not engine truth).
Env: TRIM_ROOT (workcell), TRIM_OUT2_PATH, TRIM_OUT2_TRAJ (reference trajectory.npz), TRIM_OUT2_DESIGN (exported design dir).
Skips print SKIP, never PASS. No simulation."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import numpy as np  # noqa: E402
import mujoco  # noqa: E402
from trimstack import insert_arm as IA, insert_cont as IC, armhold_law as AH, arm_fk  # noqa: E402
from trimstack.insert_cont import PATH_JOINTS  # noqa: E402
from trimstack.test_insert_cont import StubBal  # noqa: E402

ROW_T = 26.96


class Skip(Exception):
    pass


def _env():
    root = os.environ.get('TRIM_ROOT'); path = os.environ.get('TRIM_OUT2_PATH'); traj = os.environ.get('TRIM_OUT2_TRAJ')
    design = os.environ.get('TRIM_OUT2_DESIGN')
    if not (root and path and traj and design):
        raise Skip('TRIM_ROOT / TRIM_OUT2_PATH / TRIM_OUT2_TRAJ / TRIM_OUT2_DESIGN unset')
    if not os.path.exists(path) or not os.path.exists(traj):
        raise Skip('path or trajectory file missing')
    return root, path, traj, design


def _load(root, path, traj, design):
    fk = arm_fk.build_arm_model_from_design(design)
    kg, com = arm_fk.part_scene_json(design)
    rdir = os.environ.get('TRIM_OUT2_RETARGET_DIR')
    retarget = None
    if rdir:                                     # the path's retarget wrapper (outside the repo, job tmp route3): the stop-to-entry route
        sys.path.insert(0, rdir)
        import insert_retarget as IR
        retarget = IR.make_retarget_fn(path)
    mod = IA.ArmInsertion(path, fk, kg, com, retarget_fn=retarget, part_geom_model=fk)
    m = mujoco.MjModel.from_xml_path(os.path.join(root, 'approach.xml'))
    z = np.load(traj, allow_pickle=True); t = z['time']; qp = z['qpos']
    row = int(np.argmin(np.abs(t - ROW_T)))
    return fk, kg, com, mod, m, t, qp, row


def test_out2_path_loads_and_matches_row_674():
    root, path, traj, design = _env()
    fk, kg, com, mod, m, t, qp, row = _load(root, path, traj, design)
    assert np.allclose(mod.shift_m, 0.0), mod.shift_m
    qa = np.array([m.jnt_qposadr[m.joint(n).id] for n in PATH_JOINTS])
    gap = float(np.max(np.abs(mod.q[0] - qp[row, qa])))
    dp = float(np.max(np.abs(mod.base_pos[0] - qp[row, 0:3])))
    print('OUT2 row %d (t %.3f s): start joints max |diff| %.4f rad; pelvis max |diff| %.4f m; path duration piece1 %.2f s' % (row, t[row], gap, dp, mod.d1))
    assert abs(t[row] - ROW_T) < 0.02
    assert gap < 0.01, gap
    assert dp < 0.002, dp


def test_out2_path_real_call_path_take_over_build_switch_and_end():
    root, path, traj, design = _env()
    fk, kg, com, mod, m, t, qp, row = _load(root, path, traj, design)
    wrist = m.body('right_wrist_yaw_link').id
    W = np.asarray(mod.W_plan, float)
    pel_xyz = np.asarray(qp[row, 0:3], float); pel_quat = np.asarray(qp[row, 3:7], float)
    class _A: pass
    a = _A(); a.kp = np.ones(m.nu); a.kd = np.ones(m.nu); a.limit = np.full(m.nu, 1e3)
    kp, kd, lim = IC.arm_gains(m, a)
    ins = dict(module=mod, arm_delay_s=2.0, cap_s=60.0, seated_hold_s=3.0,
               truth=lambda _t: (W, pel_xyz, pel_quat),
               law_build=lambda j, imu, pxyz, Wt: AH.build_hold_law(m, mod.q, PATH_JOINTS, j, imu, pxyz, wrist, kg, Wt, com))
    c = IC.Continuation(None, m, np.zeros(12, int), lambda tt, j, q: StubBal(np.full(12, 2.0)), (kp, kd), lim, np.full(12, 1e3),
                        IC.feet_fn(m), log=lambda *x: None, hold_s=1.0, insert=ins)
    joints = np.asarray(qp[row, 7:50], float).copy()
    arm_idx = np.asarray(c.arm_q)
    joints[arm_idx] = mod.q[0]                                # arm_q indexes the 43-vector already
    r = np.zeros(43); g = np.zeros(3); qz = pel_quat
    marks = {}
    for k in range(16000):                                    # 16 s of continuation time (1 kHz): past the path end (4.31 + 8.96 s)
        tk = k * 0.001
        if c.ins_build is not None and 'build' not in marks:
            marks['build'] = tk
        if c.ins_state == 'arm' and 'arm' not in marks:
            marks['arm'] = tk
        if c.ins_law is not None and 'switch' not in marks:
            marks['switch'] = tk
        if c.ins_build is not None and c.ins_state == 'arm' and c.ins_law is None and tk - c.ins_t_arm >= IC.INS_LAW_SWITCH_S - 1e-9:
            c.ins_build.result()                              # the build is awaited by the switch itself (bounded)
        legs, arm_out, reason = c.update(tk, joints, r, g, qz, True, np.zeros(12), None)
        if c.state == 'done':
            marks['end'] = tk; marks['reason'] = c.reason
            break
        assert legs is None or np.all(np.isfinite(legs)), (k, legs)
    print('OUT2 real call path marks (s):', {k: (round(v, 3) if isinstance(v, float) else v) for k, v in marks.items()})
    assert 'build' in marks and 'arm' in marks and 'switch' in marks, marks
    assert abs((marks['arm'] - marks['build']) - 2.0) < 0.02, marks          # build at take-over, arm start 2.0 s later (arm delay)
    assert abs((marks['switch'] - marks['arm']) - IC.INS_LAW_SWITCH_S) < 0.02, marks
    assert mod.path_idx / 100.0 > 0.0 or c.state == 'done', 'the module must advance along the path'
    assert c.ins_law is not None
    assert 'hold law' not in str(marks.get('reason', '')), marks           # the law itself did not fail (the retreat is the no-retarget end)



def test_out2_path_refused_at_take_over_without_retarget_function():
    """S0-16: insert mode with require_retarget and no retarget function ends at take-over with an explicit reason (no silent
    retreat after part of the path)."""
    root, path, traj, design = _env()
    fk, kg, com, mod, m, t, qp, row = _load(root, path, traj, design)
    wrist = m.body('right_wrist_yaw_link').id
    W = np.asarray(mod.W_plan, float); pel_xyz = np.asarray(qp[row, 0:3], float); pel_quat = np.asarray(qp[row, 3:7], float)
    class _A: pass
    a = _A(); a.kp = np.ones(m.nu); a.kd = np.ones(m.nu); a.limit = np.full(m.nu, 1e3)
    kp, kd, lim = IC.arm_gains(m, a)
    ins = dict(module=mod, arm_delay_s=2.0, cap_s=60.0, seated_hold_s=3.0, require_retarget=True,
               truth=lambda _t: (W, pel_xyz, pel_quat),
               law_build=lambda j, imu, pxyz, Wt: AH.build_hold_law(m, mod.q, PATH_JOINTS, j, imu, pxyz, wrist, kg, Wt, com))
    c = IC.Continuation(None, m, np.zeros(12, int), lambda tt, j, q: StubBal(np.full(12, 2.0)), (kp, kd), lim, np.full(12, 1e3),
                        IC.feet_fn(m), log=lambda *x: None, hold_s=1.0, insert=ins)
    joints = np.asarray(qp[row, 7:50], float).copy()
    arm_idx = np.asarray(c.arm_q)
    joints[arm_idx] = mod.q[0]
    r = np.zeros(43); g = np.zeros(3); qz = pel_quat
    t_end = None
    for k in range(6000):
        tk = k * 0.001
        c.update(tk, joints, r, g, qz, True, np.zeros(12), None)
        if c.state == 'done':
            t_end = tk; break
    print('OUT2 refusal: ends at %s s with: %s' % (t_end, c.reason))
    assert t_end is not None and 'no retarget function' in c.reason, (t_end, c.reason)
    assert c.ins_t_arm is None, 'the arm must not start'



SLOW14 = os.environ.get('TRIM_OUT2_SLOW14', '')     # the slow14 path (sha256 6f5960ef7a07889e...)


def _planned_drive(root, path, traj, design, n_ticks):
    fk = arm_fk.build_arm_model_from_design(design); kg, com = arm_fk.part_scene_json(design)
    mod = IA.ArmInsertion(path, fk, kg, com, part_geom_model=fk, planned=True)
    m = mujoco.MjModel.from_xml_path(os.path.join(root, 'approach.xml'))
    z = np.load(traj, allow_pickle=True); t = z['time']; qp = z['qpos']
    row = int(np.argmin(np.abs(t - ROW_T)))
    wrist = m.body('right_wrist_yaw_link').id
    W = np.asarray(mod.W_plan, float); pel_xyz = np.asarray(qp[row, 0:3], float); pel_quat = np.asarray(qp[row, 3:7], float)
    class _A: pass
    a = _A(); a.kp = np.ones(m.nu); a.kd = np.ones(m.nu); a.limit = np.full(m.nu, 1e3)
    kp, kd, lim = IC.arm_gains(m, a)
    ins = dict(module=mod, arm_delay_s=2.0, cap_s=60.0, seated_hold_s=3.0, require_retarget=False, correction='path as planned, no correction',
               truth=lambda _t: (W, pel_xyz, pel_quat),
               law_build=lambda j, imu, pxyz, Wt: AH.build_hold_law(m, mod.q, PATH_JOINTS, j, imu, pxyz, wrist, kg, Wt, com))
    logs = []
    c = IC.Continuation(None, m, np.zeros(12, int), lambda tt, j, q: StubBal(np.full(12, 2.0)), (kp, kd), lim, np.full(12, 1e3),
                        IC.feet_fn(m), log=lambda *x: logs.append(' '.join(str(y) for y in x)), hold_s=1.0, insert=ins)
    joints = np.asarray(qp[row, 7:50], float).copy()
    arm_idx = np.asarray(c.arm_q)
    joints[arm_idx] = mod.q[0]
    r = np.zeros(43); g = np.zeros(3); qz = pel_quat
    marks = {}
    for k in range(n_ticks):
        tk = k * 0.001
        if c.ins_state == 'arm' and 'arm' not in marks:
            marks['arm'] = tk
        if c.ins_build is not None and c.ins_state == 'arm' and c.ins_law is None and tk - c.ins_t_arm >= IC.INS_LAW_SWITCH_S - 1e-9:
            c.ins_build.result()
        if c.ins_t_seat is not None and 'seated' not in marks:
            marks['seated'] = tk
        legs, arm_out, reason = c.update(tk, joints, r, g, qz, True, np.zeros(12), None)
        if c.state == 'done':
            marks['end'] = tk; marks['reason'] = c.reason
            break
    return mod, c, marks, logs


def test_planned_path_plays_to_the_end_then_holds_3_s_and_ends():
    """S0-16 (TRIM_INSERT_NO_RETARGET=1, 'path as planned, no correction'): the slow14 path plays to its end (no retarget), the run
    holds 3 s at the end and ends with the seated reason. No lowering or release in S0-16."""
    root, path, traj, design = _env()
    if not SLOW14 or not os.path.exists(SLOW14):
        raise Skip('TRIM_OUT2_SLOW14 unset')
    mod, c, marks, logs = _planned_drive(root, SLOW14, traj, design, 26000)
    print('OUT2 slow14 planned marks (s):', {k: (round(v, 3) if isinstance(v, float) else v) for k, v in marks.items()})
    assert 'seated' in marks and 'end' in marks, marks
    assert 'seated, 3.0 s hold complete' in marks['reason'], marks['reason']
    assert abs((marks['end'] - marks['seated']) - 3.0) < 0.02, marks
    assert any('correction: path as planned, no correction' in x for x in logs), 'the correction label must be logged'
    assert c.ins_t_seat is not None


def test_nonzero_pel_shift_is_refused_without_the_test_flag():
    root, path, traj, design = _env()
    os.environ.pop('TRIM_TEST_PEL_SHIFT', None)
    fk = arm_fk.build_arm_model_from_design(design); kg, com = arm_fk.part_scene_json(design)
    m = mujoco.MjModel.from_xml_path(os.path.join(root, 'approach.xml'))
    z = np.load(SLOW14, allow_pickle=True)
    scratch = os.environ.get('TRIM_TEST_SCRATCH')
    if not scratch or not SLOW14:
        raise Skip('TRIM_TEST_SCRATCH / TRIM_OUT2_SLOW14 unset')
    tmp = os.path.join(scratch, 'shift_test_slow14.npz')
    d = {k: z[k] for k in z.files}; d['shift_m'] = np.array([0.01, 0.0])
    np.savez(tmp, **d)
    try:
        IA.ArmInsertion(tmp, fk, kg, com, part_geom_model=fk)
    except ValueError as exc:
        assert 'refused' in str(exc), exc
    else:
        raise AssertionError('a nonzero shift in the path must be refused')
    try:
        AH.build_hold_law(m, z['q'], PATH_JOINTS, np.zeros(43), np.array([1.0, 0, 0, 0]), np.zeros(3), m.body('right_wrist_yaw_link').id,
                          kg, np.eye(4), com, pel_shift=(0.01, 0.0, 0.0))
    except ValueError as exc:
        assert 'refused' in str(exc), exc
    else:
        raise AssertionError('a nonzero pel_shift must be refused')
    print('PASS checks: nonzero shift refused in the path and in the law builder')



def test_failing_law_build_ends_the_run_with_a_reason():
    """S0-16: a law build that raises ends the run FAILED at the switch (no silent continuation on the hold law)."""
    root, path, traj, design = _env()
    fk, kg, com, mod, m, t, qp, row = _load(root, path, traj, design)
    wrist = m.body('right_wrist_yaw_link').id
    W = np.asarray(mod.W_plan, float); pel_xyz = np.asarray(qp[row, 0:3], float); pel_quat = np.asarray(qp[row, 3:7], float)
    class _A: pass
    a = _A(); a.kp = np.ones(m.nu); a.kd = np.ones(m.nu); a.limit = np.full(m.nu, 1e3)
    kp, kd, lim = IC.arm_gains(m, a)
    def bad_build(j, imu, pxyz, Wt):
        raise ValueError('planted build failure')
    ins = dict(module=mod, arm_delay_s=2.0, cap_s=60.0, seated_hold_s=3.0, truth=lambda _t: (W, pel_xyz, pel_quat), law_build=bad_build)
    c = IC.Continuation(None, m, np.zeros(12, int), lambda tt, j, q: StubBal(np.full(12, 2.0)), (kp, kd), lim, np.full(12, 1e3),
                        IC.feet_fn(m), log=lambda *x: None, hold_s=1.0, insert=ins)
    joints = np.asarray(qp[row, 7:50], float).copy()
    arm_idx = np.asarray(c.arm_q); joints[arm_idx] = mod.q[0]
    r = np.zeros(43); g = np.zeros(3)
    for k in range(6000):
        c.update(k * 0.001, joints, r, g, pel_quat, True, np.zeros(12), None)
        if c.state == 'done':
            break
    print('OUT2 failing build ends with: %s' % c.reason)
    assert c.state == 'done' and c.reason.startswith('FAILED') and 'hold law' in c.reason, c.reason



def _provider_drive(provider, ticks, gate=None, law=False, h=False):
    """Continuation at the take-over with a path provider (no file path): returns (c, logs, mod)."""
    root, path, traj, design = _env()
    fk, kg, com, _m, m, t, qp, row = _load(root, path, traj, design)
    mod = IA.ArmInsertion(None, fk, kg, com, part_geom_model=fk, planned=True)
    W = np.asarray(np.load(SLOW14, allow_pickle=False)['W'], float)
    pel_xyz = np.asarray(qp[row, 0:3], float); pel_quat = np.asarray(qp[row, 3:7], float)
    class _A: pass
    a = _A(); a.kp = np.ones(m.nu); a.kd = np.ones(m.nu); a.limit = np.full(m.nu, 1e3)
    kp, kd, lim = IC.arm_gains(m, a)
    ins = dict(module=mod, arm_delay_s=2.0, cap_s=60.0, seated_hold_s=3.0, require_retarget=False,
               correction='constant path at the present pose (S0-16a)', path_provider=provider,
               truth=lambda _t: (W, pel_xyz, pel_quat))
    wrist = m.body('right_wrist_yaw_link').id
    if h:
        adr_h = [m.jnt_qposadr[m.joint(n).id] - 7 for n in PATH_JOINTS]
        ins['h_build'] = lambda j, imu, pxyz, Wt: AH.build_hold_law(m, np.tile(np.asarray(j, float)[adr_h], (2, 1)), list(PATH_JOINTS), j, imu, pxyz, wrist, kg, Wt, com, split_prep=True)
    if law:
        wrist = m.body('right_wrist_yaw_link').id
        ins['law_build'] = lambda j, imu, pxyz, Wt: AH.build_hold_law(m, mod.q, PATH_JOINTS, j, imu, pxyz, wrist, kg, Wt, com)
    logs = []
    c = IC.Continuation(None, m, np.zeros(12, int), lambda tt, j, q: StubBal(np.full(12, 2.0)), (kp, kd), lim, np.full(12, 1e3),
                        IC.feet_fn(m), log=lambda *x: logs.append(' '.join(str(y) for y in x)), hold_s=20.0, insert=ins)
    if gate is not None:
        c.gate = gate
    joints = np.asarray(qp[row, 7:50], float).copy()
    arm_idx = np.asarray(c.arm_q); joints[arm_idx] = np.asarray(qp[row, 7:50], float)[arm_idx]
    r = np.zeros(43); g = np.zeros(3)
    for k in range(ticks):
        c.update(k * 0.001, joints, r, g, pel_quat, True, np.zeros(12), None)
        if c.state == 'done':
            break
    return c, logs, mod


def test_constant_provider_builds_the_path_from_the_present_pose():
    """S0-16a: provider 'constant' (row 0 = present pose and joints, all rows the same, 20 s); the arm starts on it, no check is skipped."""
    root, path, traj, design = _env()
    if not SLOW14 or not os.path.exists(SLOW14):
        raise Skip('TRIM_OUT2_SLOW14 unset')
    prov = IA.constant_provider(SLOW14, duration_s=20.0)
    c, logs, mod = _provider_drive(prov, 3500)
    print('OUT2 constant provider: source %s; ends %s' % (mod.path_source, c.reason))
    assert mod.path_ready and mod.path_source.startswith('provider: constant'), mod.path_source
    assert np.allclose(mod.q, mod.q[0]) and np.allclose(mod.base_pos, mod.base_pos[0]), 'constant rows'
    assert len(mod.t) == 2001 and abs(mod.t[-1] - 20.0) < 1e-9
    assert any('insert arm starts' in x for x in logs), 'the arm must start on the constant path'
    assert not str(c.reason).startswith('FAILED'), c.reason


def test_refusing_provider_ends_failed_before_the_arm_moves():
    """S0-16a: a provider that refuses ends FAILED at the arm start, with its reason, and the arm never starts."""
    def refuse(pose, joints, W):
        raise IA.ArmPathRefused('test refusal (planted)')
    c, logs, mod = _provider_drive(refuse, 3500)
    print('OUT2 refusing provider ends with: %s' % c.reason)
    assert c.reason.startswith('FAILED') and 'path provider refused' in c.reason and 'test refusal' in c.reason, c.reason
    assert not any('insert arm starts' in x for x in logs), 'the arm must not start'
    assert not mod.path_ready


def test_constant_provider_refuses_non_finite_pose():
    if not SLOW14 or not os.path.exists(SLOW14):
        raise Skip('TRIM_OUT2_SLOW14 unset')
    prov = IA.constant_provider(SLOW14)
    bad = np.array([np.nan, 0, 0]); quat = np.array([1.0, 0, 0, 0])
    try:
        prov(pose=(bad, quat), joints=np.zeros(8), W=np.eye(4))
    except IA.ArmPathRefused as exc:
        assert 'not finite' in str(exc), exc
    else:
        raise AssertionError('a non-finite pose must be refused by the constant provider')
    print('PASS checks: constant provider refuses a non-finite pose')



class _NeverFlat:
    def flat(self, joints, imu_quat):
        return False, {'tilt_left_deg': 3.0, 'tilt_right_deg': 0.1, 'between_deg': 3.0, 'dz_mm': 0.0}


def test_feet_gate_fails_without_arm_start_when_feet_never_flat():
    """S0-16 item 1: the take-over waits at most 4 s for flat feet, then FAILED; the arm never starts."""
    c, logs, mod = _provider_drive(IA.constant_provider(SLOW14), 6500, gate=_NeverFlat())
    print('OUT2 never-flat feet end: %s' % c.reason)
    assert c.reason.startswith('FAILED: insert feet not flat within 4.0 s'), c.reason
    assert not any('insert arm starts' in x for x in logs), 'the arm must not start'
    assert not mod.path_ready



def test_constant_path_with_hold_law_runs_to_the_end_without_a_failure():
    """S0-16a (review B1): the hold law is built from the path that exists after the arm start; the switch happens and the run
    ends at the hold, labelled as a constant-path hold (no insertion)."""
    if not SLOW14 or not os.path.exists(SLOW14):
        raise Skip('TRIM_OUT2_SLOW14 unset')
    c, logs, mod = _provider_drive(IA.constant_provider(SLOW14, duration_s=20.0), 21500, law=True)
    print('OUT2 constant path with hold law ends: %s' % c.reason)
    assert any('insert arm starts' in x for x in logs), 'the arm must start'
    assert not any('FAILED' in x for x in logs), [x for x in logs if 'FAILED' in x][:3]
    assert c.reason.startswith('insert: constant path') and 'NO insertion' in c.reason, c.reason
    assert c.ins_law is not None, 'the hold law must be built and switched in'



def test_takeover_into_h_law_builds_at_take_over_and_arm_starts():
    """S0-16a3: take-over into the H law (two equal rows built from the stand), no balance law; the arm starts on the constant path."""
    if not SLOW14 or not os.path.exists(SLOW14):
        raise Skip('TRIM_OUT2_SLOW14 unset')
    c, logs, mod = _provider_drive(IA.constant_provider(SLOW14, duration_s=20.0), 3500, h=True)
    print('OUT2 H take-over: %s' % [x for x in logs if 'H law' in x or 'FAILED' in x][:3])
    assert any('insert H law built' in x for x in logs), 'the H law must be built at take-over'
    assert any('insert arm starts' in x for x in logs), 'the arm must start'
    assert not any(x.startswith('FAILED') for x in logs), [x for x in logs if 'FAILED' in x][:2]
    assert c.bal.__class__.__name__ == '_HoldTorque', 'the take-over law must be H, not the balance law'


if __name__ == '__main__':
    for fn in (test_out2_path_loads_and_matches_row_674, test_out2_path_real_call_path_take_over_build_switch_and_end,
               test_out2_path_refused_at_take_over_without_retarget_function, test_nonzero_pel_shift_is_refused_without_the_test_flag,
               test_failing_law_build_ends_the_run_with_a_reason, test_constant_provider_builds_the_path_from_the_present_pose,
               test_refusing_provider_ends_failed_before_the_arm_moves, test_feet_gate_fails_without_arm_start_when_feet_never_flat, test_constant_path_with_hold_law_runs_to_the_end_without_a_failure, test_takeover_into_h_law_builds_at_take_over_and_arm_starts, test_constant_provider_refuses_non_finite_pose,
               test_planned_path_plays_to_the_end_then_holds_3_s_and_ends):
        try:
            fn(); print('PASS', fn.__name__)
        except Skip as s:
            print('SKIP', fn.__name__, '(%s)' % s)
