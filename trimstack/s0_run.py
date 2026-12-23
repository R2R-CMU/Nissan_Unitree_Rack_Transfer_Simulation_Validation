"""S0 launcher. Stage 1 (checks, segments) always runs; stage 2 (the physics run) runs with --run. Only code from this
worktree is used; the data files (wrist targets, timing, in-hand transform) and the chain file are numbers only.

usage: python -B -I -c "import sys; sys.path.insert(0,'<repo>'); from trimstack import s0_run; s0_run.main(['--store', STORE, '--run'])"
STORE is an EMPTY folder made by mktemp (fresh store). -I ignores PYTHONPATH, so the path is inserted explicitly."""
import argparse, json, os, sys
from pathlib import Path
import numpy as np

WT = Path(__file__).resolve().parents[1]
from trimstack.s0_paths import get as _path
ROOT = _path('ROOT')
DATA = Path(_path('DATA'))
CHAIN = Path(_path('CHAIN'))
START_TRAJ = Path(_path('START_TRAJ'))   # S0-4 start row 488
START_ROW = 488
START_XY, START_YAW_DEG = (-1.40, 0.0), 20.0
WRIST_LIMIT_MM = 0.5
LIBRARY = _path('LIBRARY')
CANDIDATE = 'part1-83-66784-c80'
PLANNER_PART_BODY = 'insert_part'   # planner model name of the welded carried part (scene name: part_S15)


ALLOWED_HOME = (_path('SHARED_HOME'), _path('RUNTIME_HOME'), 'site-packages')
HOME_PREFIX = os.path.expanduser('~') + os.sep


def guard_imports(verbose=True):
    """Every loaded module under the user's home directory must be in this worktree or in the runtime / site-packages. Any
    trimstack module outside this worktree raises. Prints the file of each trimstack module."""
    bad = []
    for name, mod in sorted(sys.modules.items()):
        f0 = getattr(mod, '__file__', None)
        if f0 is None:
            continue
        f = Path(f0).resolve()
        if name.startswith('trimstack') and verbose:
            print('IMPORTED', name, f, flush=True)
        if name.startswith('trimstack') and WT not in f.parents:
            bad.append(str(f))
        elif str(f).startswith(HOME_PREFIX) and WT not in f.parents and not any(a in str(f) for a in ALLOWED_HOME):
            bad.append(str(f))
    if bad:
        raise RuntimeError('module outside s0-bench: %s' % bad[:5])


def load_chain(balance):
    d = np.load(DATA)
    t_of, t_ramp = np.asarray(d['t_of'], float), float(d['T_RAMP'])
    arm, waist = balance.load_chain(str(CHAIN), t_of, t_ramp)
    base = np.asarray(np.load(CHAIN)['base'], float)
    return d, arm, waist, base


def sensed_joint_names(model):
    """Sensed index (qpos adr - 7) -> joint name, for the 43 arm/leg/waist joints of a model."""
    names = {}
    for jn in range(model.njnt):
        adr = int(model.jnt_qposadr[jn]) - 7
        if 0 <= adr < 43:
            names[adr] = model.joint(jn).name
    return names


def assert_names(bench, planner):
    """LOW-3 / M5: every actuator's joint NAME (bench model) equals the planner model's joint name at the same sensed
    index; the slices are checked by name prefix; the order is the planner's order (name-checked)."""
    m, pm = bench.m, planner.m
    bnames, pnames = sensed_joint_names(m), sensed_joint_names(pm)
    assert len(bnames) == 43 and len(pnames) == 43, 'sensed joint map incomplete'
    for a in range(m.nu):
        jn = m.joint(int(m.actuator_trnid[a, 0])).name
        assert m.actuator(a).name == jn, 'actuator %d %s is not its joint %s' % (a, m.actuator(a).name, jn)
        idx = int(planner.arm.order[a])
        assert bnames[idx] == pnames[idx] == jn, 'actuator %s: bench %s, planner %s at sensed %d' % (jn, bnames[idx], pnames[idx], idx)
    for i_ in range(12, 15): assert pnames[i_].startswith('waist'), pnames[i_]
    for i_ in range(15, 22): assert pnames[i_].startswith('left_') and 'hand' not in pnames[i_], pnames[i_]
    for i_ in range(22, 29): assert pnames[i_].startswith('left_hand'), pnames[i_]
    for i_ in range(29, 36): assert pnames[i_].startswith('right_') and 'hand' not in pnames[i_], pnames[i_]
    for i_ in range(36, 43): assert pnames[i_].startswith('right_hand'), pnames[i_]
    fingers = list(planner.arm.fingers)
    for i_, fn in enumerate(fingers):
        assert pnames[43 - len(fingers) + i_] == fn, 'finger %s vs %s' % (fn, pnames[43 - len(fingers) + i_])
    return True


def sensed_from_motor(order, motor43):
    out = np.empty(43)
    out[np.asarray(order, int)] = np.asarray(motor43, float)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--store', required=True, help='an EMPTY folder made by mktemp (fresh store); check/ and run/ go inside')
    ap.add_argument('--run', action='store_true', help='stage 2: the physics run (stand, segments, recording)')
    ap.add_argument('--heading-hold', action='store_true', help='S0-8 C1b: the stand faces the seeded start heading')
    ap.add_argument('--hold-offset-deg', type=float, default=0.0, help='S0-8j: offset of the held reference (deg)')
    ap.add_argument('--hold-times', default='6.935,7.650,8.670', help='S0-8s HOLD: route times of knots 20, 26, 32 (s)')
    ap.add_argument('--mode', default='C4', choices=MODES, help='C1 settle only; C1c held reference schedule; C2 waist only (timed route); C20 control, waist held; C2p/C2r/C2y one waist axis; C3 and C4 not built yet')
    args = ap.parse_args(argv)
    global HOLD_TIMES
    HOLD_TIMES = [float(x) for x in args.hold_times.split(',') if x.strip()]
    if args.mode == 'HOLD':
        # S0-8u: hold times must lie inside the route (0 < t < end), be on the route grid, and be at least 0.05 s apart
        route_end = float(np.load(STILL_ROUTE, allow_pickle=True)['t_s'][-1])
        if not HOLD_TIMES:
            raise SystemExit('HOLD needs at least one hold time in --hold-times')
        for h in sorted(HOLD_TIMES):
            if not (0.0 < h < route_end - 0.005):
                raise SystemExit('hold time %.4f is outside the route (0, %.4f)' % (h, route_end))
        srt = sorted(HOLD_TIMES)
        if any(b - a < 0.05 for a, b in zip(srt[:-1], srt[1:])):
            raise SystemExit('hold times closer than 0.05 s (near duplicates): %s' % args.hold_times)
        HOLD_TIMES = srt
    if args.heading_hold and not args.run:
        raise SystemExit('--heading-hold needs --run')
    if args.mode == 'C1c' and not args.heading_hold:
        raise SystemExit('C1c needs --heading-hold')
    if args.hold_offset_deg != 0.0 and not args.heading_hold:
        raise SystemExit('--hold-offset-deg needs --heading-hold')
    if args.hold_offset_deg != 0.0 and args.mode == 'C1c':
        raise SystemExit('C1c takes no offset (its reference is the schedule)')
    if args.mode in FIXED_STAND_MODES and not args.heading_hold:
        raise SystemExit('C2 to C4 need --heading-hold (S0-8f)')
    store = Path(args.store)
    if not store.is_dir() or any(store.iterdir()):
        raise SystemExit('store must be an existing empty folder: %s' % store)
    out = store / 'check'
    out.mkdir()

    import trimstack.balance_s0 as B
    from trimstack.insert_plan import InsertPlanner
    guard_imports()

    d, arm, waist, chain_base = load_chain(B)
    guard_imports(verbose=False)
    knots = [int(k) for k in d['knots']]
    planner = InsertPlanner(ROOT, 'D01', chain_base, torso_align=np.array([-0.2, 0., 0.]),
                            torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
    planner.set_in_hand(np.asarray(d['inh'], float))
    report = {'worktree': str(WT), 'data': str(DATA), 'chain': str(CHAIN)}

    # 1. wrist check with s0-bench forward kinematics against the stored wrist targets (+dz); rotation too (LOW-2)
    from scipy.spatial.transform import Rotation as Rot
    tg_p, tg_R = np.asarray(d['tg_p'], float), np.asarray(d['tg_R'], float)
    kn0 = np.asarray(d['kn0'], float)
    worst, rot_worst = 0.0, 0.0
    for i, k in enumerate(knots):
        q43 = B.posture_q(kn0, arm[k], waist[k], np.zeros(7))
        p, R = planner._fk(np.concatenate([chain_base, q43]))
        err = 1e3 * np.linalg.norm(p - tg_p[i] - np.array([0, 0, B.dz_of(k)]))
        worst = max(worst, err)
        rot_worst = max(rot_worst, np.degrees(np.linalg.norm(Rot.from_matrix(R @ tg_R[i].T).as_rotvec())))
    report['wrist_worst_mm'] = round(worst, 4)
    report['wrist_rot_worst_deg'] = round(float(rot_worst), 4)
    report['wrist_pass'] = bool(worst < WRIST_LIMIT_MM and rot_worst < 0.5)
    print('WRIST s0-bench FK worst %.4f mm, rot %.4f deg -> %s' % (worst, rot_worst, 'PASS' if report['wrist_pass'] else 'FAIL'), flush=True)

    # 2. start row (S0-4): transform to x -1.40, y 0, yaw 20 deg; zero velocities
    tz = np.load(START_TRAJ)
    q260 = np.asarray(tz['qpos'], float)[START_ROW]
    q_start = B.planar_transform(q260, START_XY, START_YAW_DEG, part_index=14)
    report['start_pelvis_xy'] = [round(float(q_start[0]), 4), round(float(q_start[1]), 4)]
    print('START pelvis', report['start_pelvis_xy'], flush=True)

    # 3. closed right hand from the library candidate (the part's grasp), segments, and checks over EVERY segment row
    lib = json.loads(Path(LIBRARY).read_text())['candidates']
    cand = next(c for c in lib if c['id'] == CANDIDATE)
    closed = np.asarray(B.closed_hand_sensed(planner, dict(zip(planner.arm.fingers, planner.closed_posture(cand)))), float)
    report['closed_hand_sensed_36_42'] = [round(float(v), 4) for v in closed]
    report['left_thumb_note'] = 'start states come from fold runs: left thumb folded (left_fold option)'
    q_hold43 = B.sensed43(q_start[:50])
    base_s0 = np.asarray(q_start[:7], float)          # the S0 start pelvis (x -1.40, yaw 20): where the run happens
    segs = B.build_segments(planner, planner.m, q_hold43, arm, waist, closed, base_s0)
    rows = []
    for name, secs, angles, _ff in segs:
        for a in np.atleast_2d(np.asarray(angles, float)):
            rows.append((name, sensed_from_motor(planner.arm.order, a)))
    report['segments'] = [[s_[0], round(float(s_[1]), 3)] for s_ in segs]
    report['start_pelvis_xy_limit_note'] = 'pelvis at x -1.40, y 0, yaw 20: the rack check uses this base'
    report['rows'] = len(rows)
    print('SEGMENTS', len(segs), 'rows', len(rows), flush=True)
    q43_list = [q for _, q in rows]
    r = B.check_no_rack(planner, base_s0, q43_list)
    report['abort_check'] = {'min_robot_mm': round(float(r[0]) * 1e3, 2), 'min_part_mm': round(float(r[1]) * 1e3, 2),
                             'rows': len(q43_list), 'note': '>= 500 mm (cap): the check reports the cap, not the true minimum'}
    print('ABORT CHECK over all rows: >= 500 mm (cap) robot and part', flush=True)
    bad = []
    for i, (name, q43) in enumerate(rows):
        c = B.path_contacts(planner.m, np.concatenate([base_s0, q43]))
        if c:
            bad.append([i, name, c[:2]])
            if len(bad) >= 5:
                break
    report['non_floor_contacts_rows_checked'] = i + 1 if bad else len(rows)
    report['non_floor_contacts_first'] = bad
    guard_imports(verbose=False)
    print('NON-FLOOR CONTACTS over all rows:', 'none' if not bad else bad[:2], flush=True)
    # MED-2: the carried part has contype/conaffinity 0 in the planner model, so contacts never list it. Distances
    # from the part's geoms to the robot's geoms (right hand and wrist excluded: the hand holds the part) and to the
    # floor, on every row, computed with mj_geomDistance (capped at 0.5 m).
    import mujoco as mj
    m, dd = planner.m, planner.arm.d
    pb = m.body(PLANNER_PART_BODY).id
    pg = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) == pb]
    hand_names = ('right_wrist', 'right_hand', 'right_wrist_yaw')
    rg = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) != pb and not (m.body(int(m.geom_bodyid[g])).name or '').startswith(hand_names)
          and (m.body(int(m.geom_bodyid[g])).name or '').startswith(('left_', 'right_', 'torso', 'pelvis', 'waist', 'head'))]
    fg = [g for g in range(m.ngeom) if (m.geom(g).name or '').startswith('floor')]
    part_robot_min, part_floor_min = 1e9, 1e9
    for name, q43 in rows:
        dd.qpos[:] = np.concatenate([base_s0, q43])[:m.nq]
        mj.mj_kinematics(m, dd)
        for g in pg:
            for h in rg:
                part_robot_min = min(part_robot_min, mj.mj_geomDistance(m, dd, g, h, 0.5, np.zeros(6)))
            for h in fg:
                part_floor_min = min(part_floor_min, mj.mj_geomDistance(m, dd, g, h, 0.5, np.zeros(6)))
    report['part_robot_min_mm'] = round(1e3 * part_robot_min, 2)
    report['part_floor_min_mm'] = round(1e3 * part_floor_min, 2)
    print('PART min to robot (no hand/wrist) %.1f mm, to floor %.1f mm' % (1e3 * part_robot_min, 1e3 * part_floor_min), flush=True)
    if part_robot_min < 0 or part_floor_min < 0:
        bad.append(['part penetration', 1e3 * min(part_robot_min, part_floor_min)])
    np.savez(out / 'segment_rows.npz', names=np.array([n for n, _ in rows]), q43=np.array([q for _, q in rows]))
    out_json = out / 'check.json'
    out_json.write_text(json.dumps(report, indent=1, default=float))
    print('REPORT', out_json, flush=True)
    # MED-1: a failed check stops the launcher; the report is written first
    if not report['wrist_pass']:
        raise RuntimeError('wrist check FAILED: %.4f mm, rot %.4f deg' % (worst, rot_worst))
    if bad:
        raise RuntimeError('non-floor contacts on the S0 path: %s' % bad[:2])
    report['_ctx'] = dict(planner=planner, arm=arm, waist=waist, chain_base=chain_base, q_start=q_start, closed=closed,
                          segs=segs, base_s0=base_s0, B=B, d=d)
    if args.run:
        run_stage2(store / 'run', report, mode=args.mode, heading_hold=args.heading_hold, hold_offset_deg=args.hold_offset_deg)
    return report


RUN_PART_BODY = 'part_S15'             # the scene (bench) name of the carried part
RIGHT_HAND_SL = slice(36, 43)          # sensed right hand indices
WEIGHTS = _path('WEIGHTS')
SETTLE_S = 3.0                         # fixed settle time (the same for all starts)
SETTLE_BASE_XY_M = 0.03                # settle limit: pelvis xy shift during the settle; above it the run is "settle failed"
SETTLE_YAW_DEG = 2.0                   # settle limit: pelvis yaw change during the settle; above it "settle failed"
HEADING_LIMIT_DEG = 2.0                # heading is MEASURED (no heading command): max yaw drift over the whole run


def state_contacts(m, qpos):
    """Part-to-right-hand contacts of a state, computed on a SEPARATE MjData (the recorder's data is never touched)."""
    import mujoco as mj
    dd = mj.MjData(m)
    dd.qpos[:] = qpos
    mj.mj_forward(m, dd)
    return finger_contacts(m, dd)


MODES = ('C1', 'C2', 'C3', 'C4', 'C1c', 'C20', 'C2p', 'C2r', 'C2y', 'STILL', 'HOLD')
FIXED_STAND_MODES = ('C2', 'C3', 'C4', 'C20', 'C2p', 'C2r', 'C2y', 'STILL', 'HOLD')
STILL_ROUTE = Path(_path('STILL_ROUTE'))   # S0-8m-A (unreviewed; free air)
STILL_HOLD_S = 10.0                              # end-posture hold after the route (S0-8m-A)
STILL_GRID_S = 0.1
HOLD_S = 15.0                                    # S0-8s hold test: hold per knot
HOLD_TIMES = []                                  # S0-8s: route times of knots 20, 26, 32 (from --hold-times)
# S0-8j: which waist axes follow the route (the others stay at the start value); C20 = control, waist held
WAIST_AXES = {'C2': ('yaw', 'roll', 'pitch'), 'C20': (), 'C2p': ('pitch',), 'C2r': ('roll',), 'C2y': ('yaw',)}          # S0-8f: 40 s stand with heading hold, then the route (no rest rule)
STAND_FIXED_S = 40.0
TIMED_ROUTE = Path(_path('TIMED_ROUTE'))
WAIST_PITCH_ROUTE = -0.08                       # the timed route fixes the waist pitch at -0.08 (not in its array)
WAIST_RAMP_S = 4.0                              # start waist -> route row 0 (S0-8g, C2)


def still_waist_segments(planner, model, q43_start, route, base7, closed7, B, hold_s=STILL_HOLD_S, holds=()):
    """S0-8u (STILL, HOLD): the route's 7 right-arm joints with the waist held at the start values. Each stretch between
    holds is ONE segment named 'LIN ...' that the bench runs with linear time (linear=True), at the route rows' own time
    step (no per-row smoothstep). A hold is a 'HOLD ...' segment of hold_s with identical rows. Then the end hold."""
    order = planner.arm.order
    path = np.asarray(route['path'], float)
    t_s = np.asarray(route['t_s'], float)
    dt = float(t_s[1] - t_s[0])
    # the route's last step is short (its end time is not a multiple of dt: 11.4967 s, last row runs at 11.500 s, posture unchanged at the end)
    assert np.allclose(np.diff(t_s)[:-1], dt, atol=1e-9), 'route rows must be uniform in time for linear execution'
    w3 = np.array([q43_start[12], q43_start[13], q43_start[14]], float)
    def row(q43):
        q50 = np.concatenate([np.asarray(base7, float), q43])
        return q43[order], B.static_ff(model, q50, order, B._part_w(planner, q50))
    def q_row(k):
        return B.posture_q(q43_start, path[k, :7], w3, closed7)
    edges = [0]
    for h, _ in sorted(holds):
        k = int(round(h / dt))
        assert abs(k * dt - h) < 1e-6 and 0 < k < len(path) - 1, 'hold time %.4f is not a route row inside the route' % h
        edges.append(k)
    edges.append(len(path) - 1)
    edges = sorted(set(edges))
    hold_map = {int(round(h / dt)): float(hs) for h, hs in holds}
    segs = []
    for i, (ka, kb) in enumerate(zip(edges[:-1], edges[1:])):
        rows_a = [row(q_row(k)) for k in range(ka, kb + 1)]
        angs = np.array([r[0] for r in rows_a]); ffs = np.array([r[1] for r in rows_a])
        segs.append(('LIN route rows %d-%d (%.3f-%.3f s)' % (ka, kb, ka * dt, kb * dt), (kb - ka) * dt, angs, ffs))
        if kb in hold_map:
            ra, fa = row(q_row(kb))
            segs.append(('HOLD at %.3f s for %.0f s' % (kb * dt, hold_map[kb]), hold_map[kb], np.vstack([ra, ra]), np.vstack([fa, fa])))
    rend, fend = row(q_row(len(path) - 1))
    segs.append(('hold end posture %.0f s' % hold_s, float(hold_s), np.vstack([rend, rend]), np.vstack([fend, fend])))
    return segs


CMD_ACCEL_LIMIT = 2.0          # S0-8u: rad/s^2, second difference of the COMMANDED posture at the route's own step
CMD_DEV_LIMIT = 1e-3          # S0-8u: rad, commanded posture against the route file


def command_check(rows, t_go, route, holds=(), mode='arm'):
    """S0-8u standing check, from the RECORDED COMMANDED posture (sensed columns 53:96 of the recorder), not from the file.
    mode 'arm' (STILL, HOLD): right arm 29:36 against the route's 7 arm columns on the route clock (holds do not advance it).
    mode 'timed' (C2): waist yaw/roll commands only; the route clock is not fixed (rest-to-rest per row), so the deviation
    against the file is NOT EVALUABLE and only the acceleration limit and the held right arm are checked.
    Returns per-joint max acceleration (second difference at the recorder step) and max speed."""
    dt_rec = float(np.median(np.diff(np.asarray(rows[:, 0], float)[:2000])))
    rec_t = np.asarray(rows[:, 0], float)
    if mode == 'arm':
        path = np.asarray(route['path'], float)
        t_s = np.asarray(route['t_s'], float)
        dt = float(t_s[1] - t_s[0])
        hold_t = sorted((float(h), float(hs)) for h, hs in holds)
        tt = np.array([t_go + k * dt + sum(hs for h, hs in hold_t if h <= k * dt + 1e-9) for k in range(len(path))])
        idx = np.clip(np.searchsorted(rec_t, tt), 0, len(rec_t) - 1)
        cmd = rows[idx][:, 82:89]                        # right arm sensed 29:36, commanded columns 53+29..53+36
        ref = path[:, :7]
    else:
        t_end = float(rec_t[-1])
        sel = (rec_t >= t_go - 1e-9) & (rec_t <= t_end)
        arm_cmd = rows[sel][:, 82:89]
        wst_cmd = rows[sel][:, 65:67]                    # waist yaw, roll commanded (53+12, 53+13)
        start = rows[np.searchsorted(rec_t, t_go - 1e-9)]
        arm_dev = np.abs(arm_cmd - start[82:89]).max()
        cmd = wst_cmd
        ref = None
    if not np.isfinite(cmd).all():
        return dict(flag=True, reason='commanded posture not finite')
    dt = dt_rec if mode != 'arm' else dt
    acc = (cmd[2:] - 2 * cmd[1:-1] + cmd[:-2]) / dt ** 2
    vel = (cmd[1:] - cmd[:-1]) / dt
    out = dict(mode=mode, max_accel_cmd=[round(float(v), 3) for v in np.abs(acc).max(axis=0)],
               max_speed_cmd=[round(float(v), 3) for v in np.abs(vel).max(axis=0)])
    bad = float(np.abs(acc).max()) > CMD_ACCEL_LIMIT
    if mode == 'arm':
        dev = np.abs(cmd - ref)
        out['max_dev_mrad'] = [round(float(v) * 1e3, 3) for v in dev.max(axis=0)]
        bad = bad or float(dev.max()) > CMD_DEV_LIMIT
        out['reason'] = 'accel %.2f rad/s^2 (limit %.1f), deviation %.3f mrad (limit %.1f)' % (
            float(np.abs(acc).max()), CMD_ACCEL_LIMIT, float(dev.max()) * 1e3, CMD_DEV_LIMIT * 1e3)
    else:
        out['max_dev_mrad'] = 'not evaluable (per-row stops, no fixed route clock)'
        bad = True                                       # coordinator (Dec 22): per-row stops count as a deviation from the file
        out['held_arm_dev_mrad'] = round(float(arm_dev) * 1e3, 3)
        out['reason'] = 'per-row stops count as deviation; waist accel %.2f rad/s^2 (limit %.1f); held arm %.3f mrad' % (
            float(np.abs(acc).max()), CMD_ACCEL_LIMIT, float(arm_dev) * 1e3)
    out['flag'] = bool(bad)
    return out


def timed_waist_segments(planner, model, q43_start, route, base7, closed7, B, axes=('yaw', 'roll', 'pitch')):
    """C2 (S0-8g): arm held at the start posture; waist yaw, roll and pitch follow the timed route (rest-to-rest per row).
    A 4 s smoothstep ramp takes the start waist to row 0 first. Returns segments (name, secs, angles motor order, ff)."""
    order = planner.arm.order
    path = np.asarray(route['path'], float)
    t_s = np.asarray(route['t_s'], float)
    arm7 = np.asarray(q43_start[29:36], float).copy()
    def row(q43):
        q50 = np.concatenate([np.asarray(base7, float), q43])
        return q43[order], B.static_ff(model, q50, order, B._part_w(planner, q50))
    w_start = np.array([q43_start[12], q43_start[13], q43_start[14]], float)
    targets = [np.array([path[k, 7] if 'yaw' in axes else w_start[0],
                         path[k, 8] if 'roll' in axes else w_start[1],
                         WAIST_PITCH_ROUTE if 'pitch' in axes else w_start[2]]) for k in range(len(path))]
    pairs = [('ramp to route row 0', WAIST_RAMP_S, w_start, targets[0])]
    for k in range(len(path) - 1):
        pairs.append(('route rows %d-%d' % (k, k + 1), float(t_s[k + 1] - t_s[k]), targets[k], targets[k + 1]))
    segs = []
    for name, secs, a, b in pairs:
        n = max(2, int(round(secs / 0.1)) + 1)
        angs, ffs = [], []
        for j in range(n):
            x = j / (n - 1)                                  # linear rows: bench.run applies the only smoothstep
            w = a + x * (b - a)
            ang, ff = row(B.posture_q(q43_start, arm7, w, closed7))
            angs.append(ang); ffs.append(ff)
        segs.append((name, secs, np.array(angs), np.array(ffs)))
    return segs

C1C_TAIL_S = 22.0           # S0-8b: schedule length after the rest rule (ramp 1 s + hold 6 s, three steps, ends at 22 s)
C1C_KNOTS = [(0., 0.), (1., -5.), (7., -5.), (8., -10.), (14., -10.), (15., -15.), (21., -15.), (22., -15.)]


def c1c_offset_deg(s_after_rule):
    """S0-8b schedule: offset of the held reference (deg, relative to the start heading), piecewise linear."""
    xs, ys = zip(*C1C_KNOTS)
    return float(np.interp(s_after_rule, xs, ys))
TEXT_NOTE = 'S0-7 C-series'
SETTLE_CHUNK_S = 0.5
RULE_WINDOW_S = 1.0
RULE_GYRO = 0.05            # rad/s: pelvis angular rate over the window (from the attitude quaternion, IMU type)
RULE_JOINT = 0.05           # rad/s: max joint rate over the window (encoder differences)
T_LIMIT_S = 30.0            # motion starts at the rule or at 30 s; C1 runs the full 30 s
HEADING_WINDOW_S = 3.0
HEADING_WINDOW_DEG = 0.3    # S0-7b: gyro heading change over the last 3 s must be below this
FALL_Z_M = 0.60             # torso height below this = fall (reported, part of run_status)


def _imu_yaw_deg(q):
    """Yaw (deg) of a wxyz quaternion."""
    w, x, y, z = q
    return float(np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))))


def _quat_angle(q0, q1):
    """Angle (rad) of the rotation from q0 to q1 (wxyz)."""
    dot = abs(float(np.dot(q0, q1)) / (np.linalg.norm(q0) * np.linalg.norm(q1)))
    return 2.0 * np.arccos(np.clip(dot, -1.0, 1.0))


def route_checks(planner, base_s0, segs, B):
    """Abort check (rack, 500 mm cap) and non-floor contacts over EVERY row of the given route (M2: for each mode)."""
    rows = []
    for name, secs, angles, _ff in segs:
        for a in np.atleast_2d(np.asarray(angles, float)):
            rows.append((name, sensed_from_motor(planner.arm.order, a)))
    r = B.check_no_rack(planner, base_s0, [q for _, q in rows])
    bad = []
    for i_, (name, q43) in enumerate(rows):
        c = B.path_contacts(planner.m, np.concatenate([base_s0, q43]))
        if c:
            bad.append([i_, name, c[:2]])
            break
    if bad:
        raise RuntimeError('non-floor contacts on the route: %s' % bad[0])
    return dict(rows=len(rows), abort_min_robot_m=round(float(r[0]), 4), abort_min_part_m=round(float(r[1]), 4))


def run_stage2(run_dir, report, mode='C4', heading_hold=False, hold_offset_deg=0.0):
    """Registration S0-7. Any failure after the store is made writes run.json with status 'aborted: ...' first."""
    run_dir.mkdir()
    try:
        return _run_stage2_body(run_dir, report, mode, heading_hold, hold_offset_deg)
    except BaseException as e:
        (run_dir / 'run_error.json').write_text(json.dumps(dict(mode=mode, heading_hold=bool(heading_hold), run_status='aborted: %s: %s' % (type(e).__name__, e),
                                                                unreviewed=True), indent=1))
        raise


def _run_stage2_body(run_dir, report, mode, heading_hold=False, hold_offset_deg=0.0):
    import mujoco as mj
    import trimstack.insert_bench as IB
    import trimstack.insert_stand as IS
    import trimstack.carry  # noqa: F401  (loaded before the guard, so a bad import fails early)
    if mode not in MODES:
        raise ValueError('mode must be one of %s' % (MODES,))
    ctx = report.pop('_ctx')
    planner, q_start, base_s0, B = ctx['planner'], ctx['q_start'], ctx['base_s0'], ctx['B']
    arm, waist, closed = ctx['arm'], ctx['waist'], np.asarray(ctx['closed'], float)
    guard_imports(verbose=False)
    env = {k: v for k, v in os.environ.items() if k.startswith('TRIM_')}
    # routes: dicts keyed by knot (as load_chain returns them); frozen parts use the start posture
    arm_use, waist_use = dict(arm), dict(waist)
    if mode == 'C2':
        waist_use = {k: np.asarray(q_start[19:22], float).copy() for k in waist}   # unused for C2 (timed route below)
    if mode == 'C3':
        arm_use = {k: np.asarray(q_start[36:43], float).copy() for k in arm}       # arm frozen at its start posture
    segs = []
    route = dict(rows=0)
    if mode not in ('C1', 'C1c'):
        q43_hold = B.sensed43(q_start[:50])
        q43_hold[RIGHT_HAND_SL] = closed
        if mode in ('STILL', 'HOLD'):
            sr = dict(np.load(STILL_ROUTE, allow_pickle=True))
            holds = [(h, HOLD_S) for h in HOLD_TIMES] if mode == 'HOLD' else ()
            segs = still_waist_segments(planner, planner.m, q43_hold, sr, base_s0, closed, B, holds=holds)
        elif mode in WAIST_AXES:
            tr = dict(np.load(TIMED_ROUTE, allow_pickle=True))
            segs = timed_waist_segments(planner, planner.m, q43_hold, tr, base_s0, closed, B, axes=WAIST_AXES[mode])
        elif mode in ('C3', 'C4'):
            raise NotImplementedError('%s needs the connecting raise and the timed arm route (S0-8g); not built yet' % mode)
        else:
            segs = B.build_segments(planner, planner.m, q43_hold, arm_use, waist_use, closed, base_s0)
        route = route_checks(planner, base_s0, segs, B)           # M2: checks for this mode before any physics
    seg_total = sum(float(sg[1]) for sg in segs)
    IB.START_STATE = np.asarray(q_start, float).copy()
    bench = IB.Bench(planner, np.asarray(q_start[:50], float), np.eye(4), base=base_s0)
    assert not bench.pin_base, 'TRIM_BENCH_PIN_BASE must be off for S0 (M4)'
    bench.reset()
    assert np.allclose(bench.d.qpos, q_start, atol=1e-12), 'start state not applied'
    assert np.allclose(bench.d.qvel, 0.), 'start velocities not zero'
    m = bench.m
    assert_names(bench, planner)
    from scipy.spatial.transform import Rotation as Rot
    pos_m, rot_m = B.relative_part_in_wrist(m, bench.d.qpos)
    inh = np.asarray(np.load(DATA)['inh'], float)
    input_error = dict(measured_vs_data_inhand_mm=round(1e3 * float(np.linalg.norm(pos_m - inh[:3, 3])), 2),
                       measured_vs_data_inhand_deg=round(float(np.degrees(np.linalg.norm(
                           (Rot.from_rotvec(rot_m) * Rot.from_matrix(inh[:3, :3]).inv()).as_rotvec()))), 2))
    part_rel0 = np.asarray(pos_m, float).copy()
    checks = {'start': state_contacts(m, bench.d.qpos)}
    rec = B.Recorder()
    rec.bind(bench)
    bench.tilt_trace = []                                        # enables the evaluator stab trace (CoM, contact box)
    legs = IS.StandLegs(ROOT, WEIGHTS, np.asarray(q_start[3:7], float), 1.40, 0.0, bench.d.qpos[7:50].copy(),
                        (STAND_FIXED_S if mode in FIXED_STAND_MODES else (max(T_LIMIT_S, T_LIMIT_S + C1C_TAIL_S) if mode == 'C1c' else T_LIMIT_S)) + seg_total + 5.0,
                        m, bench.order, 0.0, ref='hold')
    bench.stand = legs
    plan_log = []                                                # S0-8j: stand stage and held heading every 0.1 s (log only)
    _legs_orig = legs.legs
    def _legs_logged(d):
        tau = _legs_orig(d)
        if not plan_log or d.time - plan_log[-1]['t'] >= 0.1 - 1e-9:
            plan_log.append(dict(t=round(float(d.time), 3), stage=str(legs.nav.stage),
                                 held_yaw_deg=None if legs.nav.skill.network.heading_hold is None else round(float(np.degrees(legs.nav.skill.network.heading_hold)), 3)))
        return tau
    legs.legs = _legs_logged
    hh_value = None
    if heading_hold:
        # S0-8 (C1b): the stand faces the seeded policy-side heading (the start heading, 20 deg), as carry._start_stand does
        from trimstack.carry import quat_yaw
        hh_value = float(quat_yaw(np.asarray(q_start[3:7], float))) + float(np.radians(hold_offset_deg))   # S0-8j: offset (deg) of the held reference
        legs.nav.skill.network.heading_hold = hh_value
        assert legs.nav.skill.network.heading_hold == hh_value
    times, poses = [], []
    q43_hold = B.sensed43(q_start[:50])
    q43_hold[RIGHT_HAND_SL] = closed                              # grip preload kept through the settle
    hold_motor = q43_hold[np.asarray(bench.order, int)]
    q50_hold = np.concatenate([base_s0, q43_hold])
    part_w = planner._part_weight_torque(q50_hold)
    ff_hold = B.static_ff(m, q50_hold, bench.order, part_w)
    yaw0 = float(np.degrees(np.arctan2(2 * (q_start[3] * q_start[6] + q_start[4] * q_start[5]),
                                       1 - 2 * (q_start[5] ** 2 + q_start[6] ** 2))))
    if mode == 'C1c' and not heading_hold:
        raise ValueError('C1c needs --heading-hold (the reference is the held heading)')
    from trimstack.carry import quat_yaw
    start_heading_rad = float(quat_yaw(np.asarray(q_start[3:7], float))) if heading_hold else None
    ref_log = []                                                 # S0-8b: (time, reference deg) at each update
    status_error = None
    t_rule = None
    t_go = None
    ends = [(0.0, np.asarray(legs.imu, float).copy(), np.asarray(bench.d.qpos[7:50], float).copy())]   # t = 0 sample
    go_snap = None                                             # set at t_go; filled in finally if the run stops earlier
    hold_stop = None                                           # S0-8s: set when the HOLD test cuts the route
    mj.set_mjcb_control(rec)
    try:
        def t_end_now():
            if mode in FIXED_STAND_MODES:
                return STAND_FIXED_S
            if mode == 'C1c' and t_rule is not None:
                return max(T_LIMIT_S, t_rule + C1C_TAIL_S)
            return T_LIMIT_S
        # C1c stops at a step boundary: a remainder under one 1 ms step rounds to zero steps and would never end
        end_tol = 0.6e-3 if mode == 'C1c' else 1e-9
        while bench.d.time < t_end_now() - end_tol:
            if mode == 'C1c' and t_rule is not None:
                # S0-8b: the held reference follows the schedule (chunk resolution 0.5 s)
                ref_deg = float(np.degrees(start_heading_rad) + c1c_offset_deg(bench.d.time - t_rule))
                legs.nav.skill.network.heading_hold = float(np.radians(ref_deg))
                ref_log.append((round(float(bench.d.time), 3), round(ref_deg, 4)))
            bench.run('settle', min(SETTLE_CHUNK_S, t_end_now() - bench.d.time), np.repeat(hold_motor[None], 2, 0),
                      np.repeat(ff_hold[None], 2, 0), times, poses)
            ends.append((float(bench.d.time), np.asarray(legs.imu, float).copy(), np.asarray(bench.d.qpos[7:50], float).copy()))
            if t_rule is None and len(ends) >= 3:
                (ta, qa, ja), (tb, qb, jb) = ends[-3], ends[-1]
                win = tb - ta
                if win <= 0:
                    raise RuntimeError('simulator time went backwards (%.4f -> %.4f)' % (ta, tb))
                g_rate = _quat_angle(qa, qb) / win
                j_rate = float(np.max(np.abs(jb - ja))) / win
                # S0-7b: heading from the gyro (legs.imu yaw) changed by less than HEADING_WINDOW_DEG over the last 3.0 s
                ok_head = False
                n_back = int(round(HEADING_WINDOW_S / SETTLE_CHUNK_S))
                if len(ends) > n_back:
                    y_now, y_then = _imu_yaw_deg(ends[-1][1]), _imu_yaw_deg(ends[-1 - n_back][1])
                    head_dy = y_now - y_then
                    ok_head = abs(B.wrap(np.radians(y_now - y_then))) < np.radians(HEADING_WINDOW_DEG)
                if g_rate < RULE_GYRO and j_rate < RULE_JOINT and ok_head:
                    if mode != 'C1c' or t_rule is None:          # S0-8b: the schedule starts at the first firing only
                        t_rule = float(tb)
                    if mode not in ('C1', 'C1c') + FIXED_STAND_MODES:
                        break
        t_go = float(bench.d.time)                               # motion starts at the rule (or 30 s; C1 runs to 30 s)
        go_snap = dict(xy=bench.d.qpos[0:2].copy(), yaw=float(quat_yaw(bench.d.qpos[3:7].copy())), part=B.relative_part_in_wrist(m, bench.d.qpos)[0].copy())
        ankle_ids = [b for b in range(m.nbody) if m.body(b).name.endswith('ankle_roll_link')]
        go_ankle = bench.d.xpos[ankle_ids].copy()
        if mode == 'C1c' and t_rule is not None:
            t_go = float(t_rule)                                     # S0-8b: the schedule starts at the rule
        if mode != 'C1':
            for name, secs, angles, ff in segs:
                if mode == 'HOLD':                                  # S0-8s: before EVERY segment, cut if a foot moved over 5 mm
                    moved = float(np.max(np.linalg.norm(bench.d.xpos[ankle_ids] - go_ankle, axis=1)))
                    if moved > 0.005:
                        hold_stop = dict(t=round(float(bench.d.time), 3), segment=name, ankle_moved_mm=round(moved * 1e3, 2))
                        break
                bench.run(name, secs, angles, ff, times, poses, linear=name.startswith('LIN '))
        checks['run_end'] = state_contacts(m, bench.d.qpos)
    except BaseException as e:                                   # evidence is written before the error is raised
        status_error = '%s: %s' % (type(e).__name__, e)
        raise
    finally:
        mj.set_mjcb_control(None)
        if t_go is None:
            t_go = float(bench.d.time)
        if go_snap is None:
            go_snap = dict(xy=bench.d.qpos[0:2].copy(), yaw=float(quat_yaw(bench.d.qpos[3:7].copy())), part=B.relative_part_in_wrist(m, bench.d.qpos)[0].copy())
        rows = np.asarray(rec.rows, float)
        rec.save(run_dir / 'recording.npz', order=bench.order)
        (run_dir / 'stab_trace.json').write_text(json.dumps(bench.stab_trace, default=float))
        (run_dir / 'plan_log.json').write_text(json.dumps(plan_log))
        new_warn = int(sum(bench.d.warning[i].number for i in range(len(bench.d.warning)))) - int(bench.warn0)
        if len(rows) == 0:
            rows = np.zeros((1, 161))
        t = rows[:, 0]
        q0 = np.asarray(q_start, float)
        yaw0_q = np.arctan2(2 * (q0[3] * q0[6] + q0[4] * q0[5]), 1 - 2 * (q0[5] ** 2 + q0[6] ** 2))
        pxy = rows[:, 2:4]
        dyaw_deg = np.degrees(np.array([B.wrap(v - yaw0_q) for v in rows[:, 9]]))
        dxy = np.linalg.norm(pxy - q0[:2], axis=1)
        after = (t >= -1e-9) if mode == 'C1' else (t >= t_go - 1e-9)        # C1: whole run
        settle_win = t <= t_go + 1e-9 if mode != 'C1' else t <= T_LIMIT_S + 1e-9
        fixed = mode in FIXED_STAND_MODES
        if fixed:                                                 # S0-8f: stand judged at the arrival pose (last 3 s before t_go)
            settle_win = (t >= t_go - 3.0 - 1e-9) & (t <= t_go + 1e-9)
            dxy_go = np.linalg.norm(pxy - go_snap['xy'], axis=1)
            yaw_go = np.degrees(np.array([B.wrap(v - go_snap['yaw']) for v in rows[:, 9]]))
            dyaw_go_now = float(np.degrees(B.wrap(go_snap['yaw'] - yaw0_q)))
        def first_time(mask):
            hit = np.where(mask)[0]
            return None if hit.size == 0 else round(float(t[hit[0]]), 3)
        foot = {}
        for name, pos, yc in (('left', rows[:, 155:158], 153), ('right', rows[:, 158:161], 154)):
            ysig = np.degrees(np.array([B.wrap(v - rows[0, yc]) for v in rows[:, yc]]))
            # (1) relative to the start of the run; (2) relative to the pose at the motion start, searched after t_go
            dpos0 = np.linalg.norm(pos - pos[0], axis=1)
            k_go = int(np.searchsorted(t, t_go - 1e-9))
            k_go = min(max(k_go, 0), len(t) - 1)
            dposg = np.linalg.norm(pos - pos[k_go], axis=1)
            ysg = np.degrees(np.array([B.wrap(v - rows[k_go, yc]) for v in rows[:, yc]]))
            foot[name] = dict(first_move_5mm_from_start_s=first_time(dpos0 > 0.005), first_yaw_2deg_from_start_s=first_time(np.abs(ysig) > 2.0),
                              first_move_5mm_after_go_s=first_time((dposg > 0.005) & (t >= t_go - 1e-9)),
                              first_yaw_2deg_after_go_s=first_time((np.abs(ysg) > 2.0) & (t >= t_go - 1e-9)),
                              max_move_from_start_m=round(float(dpos0.max()), 4), max_yaw_from_start_deg=round(float(np.abs(ysig).max()), 2))
        com = []
        n_nocontact = 0
        for r_ in bench.stab_trace:                              # stab_row: [t, name, com_x, com_y, n_feet, box, ...]
            if r_[5] is None:
                n_nocontact += 1
                continue
            x0, x1, y0, y1 = r_[5]
            com.append((float(r_[0]), min(r_[2] - x0, x1 - r_[2], r_[3] - y0, y1 - r_[3])))
        com_margin = None
        if com:
            after_m = [v for tt, v in com if tt >= t_go - 1e-9] if mode != 'C1' else [v for _, v in com]
            com_margin = dict(min_after_motion_m=round(min(after_m), 4) if after_m else None,
                              min_run_m=round(min(v for _, v in com), 4), samples=len(com), samples_no_ankle_contact=n_nocontact,
                              note='contact-based box of the ankle-roll contacts (evaluator), world-axis box, not the foot geometry; with the robot at yaw 20 deg the margin can be overstated')
        fin_motor = [a for a in range(m.nu) if m.joint(int(m.actuator_trnid[a, 0])).name.startswith('right_hand')]
        ctrl_m = rows[:, 96:139]
        wrist = rows[:, 139:142]
        part_wrist_now = B.relative_part_in_wrist(m, bench.d.qpos)[0]
        part_wrist_drift = float(np.linalg.norm(part_wrist_now - (go_snap['part'] if mode in FIXED_STAND_MODES else part_rel0)))   # S0-8f: from arrival
        fail = getattr(legs, 'fail', None)
        torso_min = float(rows[:, 1].min())
        fall = bool(torso_min < FALL_Z_M or fail is not None)
        pelvis_env, pelvis_env_go = {}, {}
        ga = t >= t_go - 1e-9
        if after.any():
            pelvis_env = dict(dx_range=[round(float(v), 4) for v in (pxy[after, 0].min() - q0[0], pxy[after, 0].max() - q0[0])],
                              dy_range=[round(float(v), 4) for v in (pxy[after, 1].min() - q0[1], pxy[after, 1].max() - q0[1])],
                              dyaw_range_deg=[round(float(dyaw_deg[after].min()), 3), round(float(dyaw_deg[after].max()), 3)],
                              endpoint_dx_dy_dyaw=[round(float(pxy[-1, 0] - q0[0]), 4), round(float(pxy[-1, 1] - q0[1]), 4), round(float(dyaw_deg[-1]), 3)])
        if mode != 'C1' and ga.any():                            # C1 has no motion window: this envelope is not defined
            kg = min(max(int(np.searchsorted(t, t_go - 1e-9)), 0), len(t) - 1)
            pelvis_env_go = dict(dx_range=[round(float(v), 4) for v in (pxy[ga, 0].min() - pxy[kg, 0], pxy[ga, 0].max() - pxy[kg, 0])],
                                 dy_range=[round(float(v), 4) for v in (pxy[ga, 1].min() - pxy[kg, 1], pxy[ga, 1].max() - pxy[kg, 1])],
                                 dyaw_range_deg=[round(float(dyaw_deg[ga].min() - dyaw_deg[kg]), 3), round(float(dyaw_deg[ga].max() - dyaw_deg[kg]), 3)])
        wrist_env = None
        if after.any():
            wrist_env = dict(min_xyz=[round(float(v), 4) for v in wrist[after].min(axis=0)],
                             max_xyz=[round(float(v), 4) for v in wrist[after].max(axis=0)])
        if fixed:
            settle_xy_max = float(dxy_go[settle_win].max()) if settle_win.any() else float('nan')
            settle_yaw_max = float(np.abs(yaw_go[settle_win]).max()) if settle_win.any() else float('nan')
            _last1 = (t >= t_go - 1.0 - 1e-9) & (t <= t_go + 1e-9)     # S0-8n: mean over the last 1.0 s before motion start
            heading_drift = abs(float(np.mean(dyaw_deg[_last1]))) if _last1.any() else abs(dyaw_go_now)
        else:
            settle_xy_max = float(dxy[settle_win].max()) if settle_win.any() else float('nan')
            settle_yaw_max = float(np.abs(dyaw_deg[settle_win]).max()) if settle_win.any() else float('nan')
            heading_drift = float(np.abs(dyaw_deg).max())
        if mode == 'C1c':
            expected_end = (max(T_LIMIT_S, t_rule + C1C_TAIL_S) if t_rule is not None else T_LIMIT_S)
        else:
            expected_end = t_go + seg_total if mode != 'C1' else float(t[-1])
            if hold_stop is not None:
                expected_end = float(hold_stop['t'])                # S0-8s: a registered cut ends the run there
        cmd_out = None
        if mode in ('STILL', 'HOLD') and t_go is not None:
            cmd_out = command_check(rows, t_go, dict(np.load(STILL_ROUTE, allow_pickle=True)), holds=[(h, HOLD_S) for h in HOLD_TIMES] if mode == 'HOLD' else (), mode='arm')
        elif mode in WAIST_AXES and t_go is not None:
            cmd_out = command_check(rows, t_go, None, mode='timed')
        items = dict(no_controller_fail=fail is None, no_new_warnings=new_warn == 0,
                     settle=bool(settle_xy_max <= SETTLE_BASE_XY_M and settle_yaw_max <= SETTLE_YAW_DEG),
                     heading=heading_drift <= HEADING_LIMIT_DEG, part_held=part_wrist_drift <= 0.02,
                     time_ok=abs(float(t[-1]) - expected_end) < 0.2,
                     finite=bool(len(rec.rows) > 0 and np.isfinite(rows).all()), no_exception=status_error is None,
                     no_fall=not fall)
        if cmd_out is not None:
            items['command'] = not cmd_out['flag']                    # S0-8u: NOT OK: command when the commanded posture is out of spec
        if mode == 'C1c':
            items['schedule_run'] = bool(t_rule is not None and float(t[-1]) >= t_rule + C1C_TAIL_S - 0.2)
        run_status = 'ok' if all(items.values()) else 'NOT OK: ' + ', '.join(k for k, v in items.items() if not v)
        rule_note = None if (t_rule is not None or mode == 'C1' or status_error is not None) else (
            'rule not met: schedule not run' if mode == 'C1c' else ('rule not met: motion started at 40 s (fixed stand)' if mode in FIXED_STAND_MODES else 'rule not met: motion started at 30 s'))
        if status_error is not None:
            run_status = 'aborted: ' + status_error
        summary = dict(mode=mode, command_check=cmd_out, hold_test=dict(times=list(HOLD_TIMES), hold_s=HOLD_S, stop=hold_stop) if mode == 'HOLD' else None, c1c_reference=list(ref_log), store=str(run_dir.parent), rows=int(len(rows)), t_end=round(float(t[-1]), 3),
                       expected_end_s=round(float(expected_end), 3), route_checks=route,
                       rule=dict(window_s=RULE_WINDOW_S, gyro_rad_s=RULE_GYRO, joint_rad_s=RULE_JOINT,
                                 quaternion='policy-side IMU attitude (legs.imu, integrated from the gyro)',
                                 heading_window_s=HEADING_WINDOW_S, heading_window_deg=HEADING_WINDOW_DEG,
                                 t_rule_s=None if t_rule is None else round(t_rule, 3), motion_start_s=round(float(t_go), 3), rule_met=t_rule is not None, note=rule_note),
                       run_status=run_status, items=items, status_error=status_error, fall=fall,
                       torso_z_min_m=round(torso_min, 4), torso_z_max_m=round(float(rows[:, 1].max()), 4),
                       settle_window_xy_max_m=round(settle_xy_max, 4), settle_window_yaw_max_deg=round(settle_yaw_max, 3),
                       heading_drift_max_deg=round(heading_drift, 3), pelvis_envelope_whole_or_after_motion=pelvis_env,
                       pelvis_envelope_relative_to_motion_start=pelvis_env_go, wrist_envelope_world=wrist_env,
                       foot_motion=foot, com_contact_box_margin=com_margin,
                       part_wrist_drift_m=round(part_wrist_drift, 4), new_warnings=new_warn,
                       controller_fail=None if fail is None else str(fail), part_finger_contacts=checks,
                       right_finger_torque_peak=[round(float(v), 4) for v in np.max(np.abs(ctrl_m[:, fin_motor]), axis=0)],
                       inhand_input_error=input_error, env_trim=env, stand_ref='hold (test condition)', stand_range_m=1.40,
                       heading_hold=dict(on=bool(heading_hold), held_yaw_deg=None if hh_value is None else round(float(np.degrees(hh_value)), 4), offset_deg=float(hold_offset_deg)),
                       left_thumb='folded (fold start state)', unreviewed=True)
        (run_dir / 'run.json').write_text(json.dumps(summary, indent=1, default=float))
        print('RUN', json.dumps({k: summary[k] for k in ('mode', 'rows', 't_end', 'run_status', 'rule')}, default=float), flush=True)
        guard_imports(verbose=False)
    return summary


def finger_contacts(m, d):
    """Part-to-right-hand contacts with their signed distances (mm), from the current state (mj_forward first)."""
    import mujoco as mj
    pb = m.body(RUN_PART_BODY).id
    out = []
    for i in range(d.ncon):
        c = d.contact[i]
        b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
        if pb in (b1, b2):
            other = m.body(b2 if b1 == pb else b1).name
            if other.startswith('right_hand') or other.startswith('right_wrist'):
                out.append([other, round(float(c.dist) * 1e3, 3)])
    return out


if __name__ == '__main__':
    main()
