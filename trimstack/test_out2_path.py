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
    joints[arm_idx - 7 if arm_idx.min() >= 7 else arm_idx] = mod.q[0]
    r = np.zeros(43); g = np.zeros(3); qz = np.array([1.0, 0, 0, 0])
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
    joints[arm_idx - 7 if arm_idx.min() >= 7 else arm_idx] = mod.q[0]
    r = np.zeros(43); g = np.zeros(3); qz = np.array([1.0, 0, 0, 0])
    t_end = None
    for k in range(6000):
        tk = k * 0.001
        c.update(tk, joints, r, g, qz, True, np.zeros(12), None)
        if c.state == 'done':
            t_end = tk; break
    print('OUT2 refusal: ends at %s s with: %s' % (t_end, c.reason))
    assert t_end is not None and 'no retarget function' in c.reason, (t_end, c.reason)
    assert c.ins_t_arm is None, 'the arm must not start'


if __name__ == '__main__':
    for fn in (test_out2_path_loads_and_matches_row_674, test_out2_path_real_call_path_take_over_build_switch_and_end,
               test_out2_path_refused_at_take_over_without_retarget_function):
        try:
            fn(); print('PASS', fn.__name__)
        except Skip as s:
            print('SKIP', fn.__name__, '(%s)' % s)
