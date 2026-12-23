"""S0 launcher. Stage 1 (checks, segments) always runs; stage 2 (the physics run) runs with --run. Only code from this
worktree is used; the data files (wrist targets, timing, in-hand transform) and the chain file are numbers only.

usage: python -B -I -c "import sys; sys.path.insert(0,'<repo>'); from trimstack import s0_run; s0_run.main(['--store', STORE, '--run'])"
STORE is an EMPTY folder made by mktemp (fresh store). -I ignores PYTHONPATH, so the path is inserted explicitly."""
import argparse, json, os, sys
from pathlib import Path
import numpy as np

WT = Path(__file__).resolve().parents[1]
from trimstack.s0_paths import get as _path
from trimstack import release_phase as RP
IMPRATIO_OVERRIDE = None
TABLE_HOLD_OVERRIDE_S = None         # S0-12l: --table-hold-s (joined tables); None = CAND_HOLD_S
RELEASE_ON = False                   # S0-13: --release (CAND-T, table hold 0)
RELEASE_ORDER = 'all'                # S0-13: --release-order
RELEASE_FINGER_OPEN = 'uniform'      # S0-13: --release-finger-open (uniform: 0.85 of the travel; per-finger: thumb 1.0 middle 0.5 index 1.0)
RELEASE_TILT_DEG = 0.0               # S0-13: --release-tilt-deg (tilt toward the rest lean before opening; 0 = off)
RELEASE_LIFT_M = 0.0                 # S0-13: --release-lift-mm / 1000 (lift before the withdrawal; 0 = off)
QUIET_THR = None                     # S0-13: quiet thresholds from --quiet-recording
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


RACK_ABORT_OVERRIDE_M = None     # S0-10 rehearsal: set from --rack-abort-mm; None = the S0 limit (balance_s0.RACK_ABORT_M)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--store', required=True, help='an EMPTY folder made by mktemp (fresh store); check/ and run/ go inside')
    ap.add_argument('--run', action='store_true', help='stage 2: the physics run (stand, segments, recording)')
    ap.add_argument('--cand-route', default=None, help='S0-9 CAND/CANDC: the candidate knot route (npz with knot, arm, waist_yaw)')
    ap.add_argument('--start-xy', nargs=2, type=float, default=None, help='S0-10: override the start base x y (m) for any mode (placed start)')
    ap.add_argument('--start-yaw-deg', type=float, default=None, help='S0-10: override the start yaw (deg) for any mode')
    ap.add_argument('--start-traj', default=None, help='S0-10: start trajectory npz (qpos 260 layout); default the S0 start trajectory')
    ap.add_argument('--start-row', type=int, default=None, help='S0-10: row of --start-traj used as the start state')
    ap.add_argument('--rack-abort-mm', type=float, default=None, help='S0-10 rehearsal: pre-physics rack abort limit (mm); 0 = measure only, no pre-physics abort')
    ap.add_argument('--heading-hold', action='store_true', help='S0-8 C1b: the stand faces the seeded start heading')
    ap.add_argument('--hold-offset-deg', type=float, default=0.0, help='S0-8j: offset of the held reference (deg)')
    ap.add_argument('--hold-times', default='6.935,7.650,8.670', help='S0-8s HOLD: route times of knots 20, 26, 32 (s)')
    ap.add_argument('--foot-check', action='store_true', help='S0-12g: hard start condition (both ankles at rest height, pelvis speed below 0.02 m/s)')
    ap.add_argument('--table-hold-s', type=float, default=None, help='S0-12l: hold at each end of a CAND-T joined table (s); 0 = no holds; default 10')
    ap.add_argument('--stand-s', type=float, default=None, help='S0-12m: fixed stand length for the fixed stand modes (s); default 40, unchanged')
    ap.add_argument('--release', action='store_true', help='S0-13: CAND-T with --table-hold-s 0 only: settle, open the hand, withdraw, stand 2 s')
    ap.add_argument('--release-order', default='all', choices=('all', 'thumb', 'fingers'), help='S0-13: finger opening order (all together, thumb first, other fingers first)')
    ap.add_argument('--release-finger-open', default='uniform', choices=('uniform', 'per-finger'), help='S0-13: opening fractions (uniform 0.85, or per-finger thumb 1.0 middle 0.5 index 1.0)')
    ap.add_argument('--release-tilt-deg', type=float, default=0.0, help='S0-13: tilt toward the rest lean about the lower edge before opening (deg; 0 = off)')
    ap.add_argument('--release-lift-mm', type=float, default=0.0, help='S0-13: lift of the hand before the withdrawal (mm; 0 = off)')
    ap.add_argument('--quiet-recording', default=None, help='S0-13: recording.npz whose 47.5-57.5 s window sets the settle thresholds (required with --release)')
    ap.add_argument('--impratio', type=float, default=None, help='DIAGNOSTIC ONLY: override the bench contact impratio')
    ap.add_argument('--mode', default='C4', choices=MODES, help='C1 settle only; C1c held reference schedule; C2 waist only (timed route); C20 control, waist held; C2p/C2r/C2y one waist axis; C3 and C4 not built yet')
    args = ap.parse_args(argv)
    global STAND_FIXED_S
    if args.stand_s is not None:
        _ms = float(args.stand_s) * 1000.0
        if not (3.0 <= float(args.stand_s) <= 40.0) or abs(_ms - round(_ms)) > 1e-6:
            raise SystemExit('--stand-s must be in [3, 40] s on the 1 ms grid (e.g. 4.0, 4.6)')
        if args.mode in ('C1', 'C1c'):
            raise SystemExit('--stand-s is not used by %s' % args.mode)
        STAND_FIXED_S = float(args.stand_s)     # S0-12m: the fixed stand length (default 40 s, unchanged)
    global IMPRATIO_OVERRIDE, TABLE_HOLD_OVERRIDE_S; IMPRATIO_OVERRIDE = args.impratio
    if args.table_hold_s is not None and not (np.isfinite(args.table_hold_s) and args.table_hold_s >= 0.0):
        raise SystemExit('--table-hold-s must be a finite value >= 0')
    TABLE_HOLD_OVERRIDE_S = args.table_hold_s
    global RELEASE_ON, RELEASE_ORDER, QUIET_THR
    if args.release:
        if args.mode != 'CAND-T':
            raise SystemExit('--release needs --mode CAND-T')
        if args.table_hold_s is None or float(args.table_hold_s) != 0.0:
            raise SystemExit('--release needs --table-hold-s 0')
        if not args.quiet_recording:
            raise SystemExit('--release needs --quiet-recording (the recording whose 47.5-57.5 s window sets the thresholds)')
        RELEASE_ON, RELEASE_ORDER = True, args.release_order
        global RELEASE_FINGER_OPEN, RELEASE_TILT_DEG, RELEASE_LIFT_M
        if args.release_tilt_deg != 0.0 or args.release_lift_mm != 0.0:
            # second review (kinematic): the tilt and lift withdrawal leave the released part in the hand's path (hand-to-part
            # -1.45 mm at 8 deg with the fade), and the tilt rows exceed the acceleration limit at 7 and 9 deg. Refused until fixed.
            # Offline hold/fade check passes (every row); the settled-rest overlap (about 3.5 mm at 8 deg + 1 mm lift, until
            # about 3.4 s of withdrawal) is still open, so the refusal stays.
            raise SystemExit('--release-tilt-deg and --release-lift-mm are not validated: the tilt/lift withdrawal is not clear of the released part; use the per-finger option alone')
        if not (0.0 <= args.release_tilt_deg <= 10.0) or not (0.0 <= args.release_lift_mm <= 5.0):
            raise SystemExit('--release-tilt-deg must be in [0, 10] and --release-lift-mm in [0, 5]')
        RELEASE_FINGER_OPEN, RELEASE_TILT_DEG, RELEASE_LIFT_M = args.release_finger_open, float(args.release_tilt_deg), float(args.release_lift_mm) / 1e3
        _rec = np.load(args.quiet_recording)
        QUIET_THR = RP.quiet_threshold_from_rows(_rec['rows'], 47.5, 57.5)
        QUIET_THR['recording'] = str(args.quiet_recording)
    else:
        if args.release_order != 'all' or args.quiet_recording or args.release_finger_open != 'uniform' or args.release_tilt_deg != 0.0 or args.release_lift_mm != 0.0:
            raise SystemExit('--release-order, --release-finger-open, --release-tilt-deg, --release-lift-mm and --quiet-recording need --release')
        RELEASE_ON, RELEASE_ORDER, QUIET_THR = False, 'all', None
        RELEASE_FINGER_OPEN, RELEASE_TILT_DEG, RELEASE_LIFT_M = 'uniform', 0.0, 0.0
    global HOLD_TIMES
    HOLD_TIMES = [float(x) for x in args.hold_times.split(',') if x.strip()]
    global CAND_ROUTE_PATH
    CAND_ROUTE_PATH = args.cand_route
    if args.mode in CAND_MODES:
        if not args.cand_route or not args.heading_hold:
            raise SystemExit('CAND/CANDC need --cand-route and --heading-hold')
    if args.mode == 'HOLD':
        # S0-8u: hold times must lie inside the route (0 < t < end), be on the route grid, and be at least 0.05 s apart
        route_end = float(np.load(STILL_ROUTE, allow_pickle=True)['t_s'][-1])
        if not HOLD_TIMES:
            raise SystemExit('HOLD needs at least one hold time in --hold-times')
        for h in sorted(HOLD_TIMES):
            if not (0.0 < h < route_end - 0.005):
                raise SystemExit('hold time %.4f is outside the route (0, %.4f)' % (h, route_end))
            if abs(h / CHECK_DT - round(h / CHECK_DT)) > 1e-6:
                raise SystemExit('hold time %.4f is not on the 5 ms route grid' % h)
        srt = sorted(HOLD_TIMES)
        # the warp needs HOLD_RAMP_S/2 before the first hold, HOLD_RAMP_S between holds, and HOLD_RAMP_S/2 after the last
        if srt[0] < HOLD_RAMP_S / 2 - 1e-9 or any(b - a < HOLD_RAMP_S - 1e-9 for a, b in zip(srt[:-1], srt[1:])) or srt[-1] + HOLD_RAMP_S / 2 > route_end + 1e-9:
            raise SystemExit('hold times too close to each other or to the route ends (need %.2f s between holds, %.2f s from the ends): %s' % (HOLD_RAMP_S, HOLD_RAMP_S / 2, args.hold_times))
        HOLD_TIMES = srt
    global RACK_ABORT_OVERRIDE_M
    if args.rack_abort_mm is not None:
        RACK_ABORT_OVERRIDE_M = float(args.rack_abort_mm) / 1e3
    else:
        RACK_ABORT_OVERRIDE_M = None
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
    tz = np.load(args.start_traj or START_TRAJ)
    q260 = np.asarray(tz['qpos'], float)[args.start_row if args.start_row is not None else START_ROW]
    report['start_source'] = dict(traj=str(args.start_traj or START_TRAJ), row=int(args.start_row if args.start_row is not None else START_ROW))
    start_xy, start_yaw = START_XY, START_YAW_DEG
    if args.mode in CAND_MODES:                         # S0-9 (decision B): the recorded S0 stance is kept; the route's own stance is not used
        report['cand_stance'] = dict(xy=list(START_XY), yaw_deg=START_YAW_DEG, route_stance_not_used=True)
    if args.start_xy is not None:
        start_xy = tuple(args.start_xy)
    if args.start_yaw_deg is not None:
        start_yaw = float(args.start_yaw_deg)
    report['start_override'] = dict(xy=list(start_xy), yaw_deg=start_yaw, used=(args.start_xy is not None or args.start_yaw_deg is not None))
    q_start = B.planar_transform(q260, start_xy, start_yaw, part_index=14)
    report['start_pelvis_xy'] = [round(float(q_start[0]), 4), round(float(q_start[1]), 4)]
    if args.foot_check:                                    # S0-12g hard start condition
        _npz = np.load(args.start_traj or START_TRAJ)
        _sp = None
        if 'pelvis_speed_mps' in _npz.files and np.size(_npz['pelvis_speed_mps']) == 1 and len(np.asarray(_npz['qpos'])) == 1:
            _sp = float(np.asarray(_npz['pelvis_speed_mps']).ravel()[0])   # one-row start files only (the speed belongs to that row)
        report['start_foot_check'] = start_foot_check(q_start, _sp, ROOT)
    print('START pelvis', report['start_pelvis_xy'], flush=True)

    # 3. closed right hand from the library candidate (the part's grasp), segments, and checks over EVERY segment row
    lib = json.loads(Path(LIBRARY).read_text())['candidates']
    cand = next(c for c in lib if c['id'] == CANDIDATE)
    closed = np.asarray(B.closed_hand_sensed(planner, dict(zip(planner.arm.fingers, planner.closed_posture(cand)))), float)
    report['closed_hand_sensed_36_42'] = [round(float(v), 4) for v in closed]
    report['left_thumb_note'] = 'start states come from fold runs: left thumb folded (left_fold option)'
    q_hold43 = B.sensed43(q_start[:50])
    base_s0 = np.asarray(q_start[:7], float)          # the S0 start pelvis (x -1.40, yaw 20): where the run happens
    # S0-9: the old S0 chain is not the candidate route; the CAND modes skip it here (their own route is checked in stage 2)
    segs = [] if args.mode in CAND_MODES else B.build_segments(planner, planner.m, q_hold43, arm, waist, closed, base_s0)
    rows = []
    for name, secs, angles, _ff in segs:
        for a in np.atleast_2d(np.asarray(angles, float)):
            rows.append((name, sensed_from_motor(planner.arm.order, a)))
    report['segments'] = [[s_[0], round(float(s_[1]), 3)] for s_ in segs]
    report['start_pelvis_xy_limit_note'] = 'pelvis at x -1.40, y 0, yaw 20: the rack check uses this base'
    report['rows'] = len(rows)
    print('SEGMENTS', len(segs), 'rows', len(rows), flush=True)
    q43_list = [q for _, q in rows]
    r = B.check_no_rack(planner, base_s0, q43_list, abort_m=(B.RACK_ABORT_M if RACK_ABORT_OVERRIDE_M is None else RACK_ABORT_OVERRIDE_M)) if q43_list else (np.inf, np.inf)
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


CAND_MODES = ('CAND', 'CANDC', 'CAND-F', 'CAND-T')
MODES = ('C1', 'C2', 'C3', 'C4', 'C1c', 'C20', 'C2p', 'C2r', 'C2y', 'STILL', 'HOLD', 'CAND', 'CANDC', 'CAND-F', 'CAND-T')
FIXED_STAND_MODES = ('C2', 'C3', 'C4', 'C20', 'C2p', 'C2r', 'C2y', 'STILL', 'HOLD', 'CAND', 'CANDC', 'CAND-F', 'CAND-T')
STILL_ROUTE = Path(_path('STILL_ROUTE'))   # S0-8m-A (unreviewed; free air)
STILL_HOLD_S = 10.0                              # end-posture hold after the route (S0-8m-A)
STILL_GRID_S = 0.1
HOLD_S = 15.0                                    # S0-8s hold test: hold per knot
CAND_ROUTE_PATH = None                           # S0-9: from --cand-route
HOLD_TIMES = []                                  # S0-8s: route times of knots 20, 26, 32 (from --hold-times)
# S0-8j: which waist axes follow the route (the others stay at the start value); C20 = control, waist held
WAIST_AXES = {'C2': ('yaw', 'roll', 'pitch'), 'C20': (), 'C2p': ('pitch',), 'C2r': ('roll',), 'C2y': ('yaw',)}          # S0-8f: 40 s stand with heading hold, then the route (no rest rule)
STAND_FIXED_S = 40.0
TIMED_ROUTE = Path(_path('TIMED_ROUTE'))
WAIST_PITCH_ROUTE = -0.08                       # the timed route fixes the waist pitch at -0.08 (not in its array)
WAIST_RAMP_S = 4.0                              # start waist -> route row 0 (S0-8g, C2)


LEAD_RAMP_S = 0.5                 # S0-8v: smoothstep (default bench law) from the settle posture to route row 0
HOLD_RAMP_S = 0.7                 # S0-8v: speed ramp 1 -> 0 -> 1 around each hold (raised cosine, sim seconds)
CHECK_DT = 0.005                  # the route grid; the command check samples the recorder on it
REC_DT = 0.001                    # recorder step


def route_clock(t_end, holds, W=HOLD_RAMP_S, dt=CHECK_DT):
    """S0-8v time warp, one table at the route grid. Returns (p, is_hold): the route clock per tick and a hold flag.
    Before a hold at h the speed factor goes 1 -> 0 over W sim seconds (route clock h-W/2 -> h); the hold is p = h for H;
    after it 0 -> 1 over W (h -> h+W/2). The joint path is the route's own; only its timing changes. No holds: p = grid."""
    ps, flags = [], []
    p0 = 0.0
    def add(vals, flag):
        ps.append(np.asarray(vals, float)); flags.append(np.full(len(vals), flag))
    for h, H in sorted(holds):
        start = h - W / 2.0
        n_run = int(round((start - p0) / dt))
        assert abs(n_run * dt - (start - p0)) < 1e-9 and n_run >= 0, 'hold %.4f is not on the grid after the previous hold' % h
        if n_run:
            add(p0 + dt * np.arange(n_run), False)
        nw = int(round(W / dt)); s = dt * np.arange(nw)
        add(start + 0.5 * s + (W / (2 * np.pi)) * np.sin(np.pi * s / W), False)
        add(np.full(int(round(H / dt)), h), True)
        add(h + 0.5 * s - (W / (2 * np.pi)) * np.sin(np.pi * s / W), False)
        p0 = h + W / 2.0
    n_last = int(round((t_end - p0) / dt)) + 1
    add(p0 + dt * np.arange(n_last), False)
    return np.concatenate(ps), np.concatenate(flags)


def route_arm(route, p):
    """The route's 7 arm columns at route clock p (linear interpolation between the route rows)."""
    t_s = np.asarray(route['t_s'], float); path = np.asarray(route['path'], float)
    return np.stack([np.interp(p, t_s, path[:, j]) for j in range(7)], axis=1)


def still_waist_segments(planner, model, q43_start, route, base7, closed7, B, hold_s=STILL_HOLD_S, holds=()):
    """S0-8v (STILL, HOLD): the route's 7 right-arm joints, waist held at the start values, run as the warped route clock
    (route_clock). Segments: one 'LEAD' smoothstep from the settle posture to route row 0 (default bench law), then the
    stretches between holds as 'LIN' segments (linear time: rows at their own 5 ms step), each hold as a 'HOLD' segment of
    identical rows, and the end hold. Every row comes from the same route clock the command check uses."""
    order = planner.arm.order
    w3 = np.array([q43_start[12], q43_start[13], q43_start[14]], float)
    def row(arm7):
        q43 = B.posture_q(q43_start, arm7, w3, closed7)
        q50 = np.concatenate([np.asarray(base7, float), q43])
        return q43[order], B.static_ff(model, q50, order, B._part_w(planner, q50))
    route_t = np.asarray(route['t_s'], float)
    t_end = float(route_t[-1])
    p, is_hold = route_clock(t_end, holds)
    arm = route_arm(route, p)
    settle = np.asarray(q43_start[29:36], float)
    segs = []
    # lead: cubic Hermite from rest at the settle posture to route row 0 with the route's own starting speed, so the
    # speed is continuous at the join; sampled at 5 ms and run as a linear segment (the bench interpolates the rows)
    n_lead = int(round(LEAD_RAMP_S / CHECK_DT)); T = LEAD_RAMP_S
    v1 = (arm[1] - arm[0]) / CHECK_DT
    u = (CHECK_DT * np.arange(n_lead + 1)) / T
    h00 = (2 * u ** 3 - 3 * u ** 2 + 1)[:, None]; h10 = (u ** 3 - 2 * u ** 2 + u)[:, None]
    h01 = (-2 * u ** 3 + 3 * u ** 2)[:, None]; h11 = (u ** 3 - u ** 2)[:, None]
    lead = h00 * settle + h01 * arm[0] + h11 * T * v1
    rows_l = [row(x) for x in lead]
    segs.append(('LIN lead to route row 0 (Hermite from rest, %.1f s)' % LEAD_RAMP_S, n_lead * CHECK_DT,
                 np.array([r[0] for r in rows_l]), np.array([r[1] for r in rows_l])))
    # split the table into contiguous blocks; consecutive segments share one boundary row (as the bench expects):
    # a LIN block runs from the last row of the previous hold to the first row of the next hold; a HOLD block is its rows
    N = len(p)
    blocks = []
    a0 = 0
    for k in range(1, N + 1):
        if k == N or is_hold[k] != is_hold[a0]:
            blocks.append((a0, k - 1, bool(is_hold[a0])))
            a0 = k
    for bi, (lo_i, hi_i, hold) in enumerate(blocks):
        if hold:
            ra = row(arm[lo_i]); n = hi_i - lo_i
            segs.append(('HOLD at %.3f s for %.3f s' % (p[lo_i], n * CHECK_DT), n * CHECK_DT,
                         np.vstack([ra[0]] * 2), np.vstack([ra[1]] * 2)))          # identical rows: two rows carry the hold
        else:
            lo = max(lo_i - 1, 0); hi = min(hi_i + 1, N - 1)
            rows = [row(arm[k]) for k in range(lo, hi + 1)]
            segs.append(('LIN route clock %.3f-%.3f s' % (p[lo], p[hi]), (hi - lo) * CHECK_DT,
                         np.array([r[0] for r in rows]), np.array([r[1] for r in rows])))
    rend = row(arm[-1])
    segs.append(('hold end posture %.0f s' % hold_s, float(hold_s), np.vstack([rend[0], rend[0]]), np.vstack([rend[1], rend[1]])))
    return segs


CMD_ACCEL_LIMIT = 2.0          # S0-8u: rad/s^2, second difference of the COMMANDED posture on the 5 ms grid
CMD_DEV_LIMIT = 1e-3           # S0-8u: rad, commanded posture against the route clock (arm mode)


def _recorded_at(rows, rec_t, dt_rec, t_stamp):
    """Recorder row whose command is for the time t_stamp + REC_DT (the row is stamped before its step)."""
    i = int(np.rint((t_stamp - rec_t[0]) / dt_rec))
    return int(np.clip(i, 0, len(rec_t) - 1))


def command_check(rows, t_go, route, holds=(), mode='arm', t_cut=None, stops=False, lead_s=LEAD_RAMP_S):
    """S0-8v standing check, from the RECORDED COMMANDED posture (sensed columns 53:96), not from the file.
    The command of tick t (on the 5 ms grid from t_go) is the recorder row stamped t - 1 ms.
    Whole motion: from t_go over the warped route clock (lead ramp, route, holds) up to t_cut if given, so holds are included.
    Speed and acceleration come from the commanded posture on that grid (second difference). mode 'arm': right arm
    (cols 82:89) also against the route clock (deviation, arm ticks only). mode 'timed' (waist modes): waist yaw/roll
    (cols 65:67) acceleration and the held arm; stops=True (per-row stops, C2) is a deviation from the file: flagged."""
    rec_t = np.asarray(rows[:, 0], float)
    if len(rec_t) < 10:
        return dict(flag=True, reason='no recorded rows')
    dt_rec = float(np.median(np.diff(rec_t[:2000])))
    t_last = float(rec_t[-1]) if t_cut is None else min(float(rec_t[-1]), float(t_cut))
    if mode == 'arm':
        t_end = float(np.asarray(route['t_s'], float)[-1])
        p, is_hold = route_clock(t_end, holds)
        n_lead = int(round(lead_s / CHECK_DT))          # 0 for the 971bbdb99 build (no lead segment)
        n_ticks = n_lead + len(p)
        tick_t = t_go + CHECK_DT * np.arange(n_ticks)
        tick_t = tick_t[tick_t <= t_last + 1e-9]
        idx = np.array([_recorded_at(rows, rec_t, dt_rec, t - REC_DT) for t in tick_t])
        cmd = rows[idx][:, 82:89]
        route_mask = np.arange(len(tick_t)) >= n_lead
        p_ticks = p[np.arange(len(tick_t))[route_mask] - n_lead]
        expect = route_arm(route, p_ticks)
    else:
        sel = (rec_t >= t_go - 1e-9) & (rec_t <= t_last + 1e-9)
        if sel.sum() < 3:
            return dict(flag=True, reason='fewer than 3 recorded rows after t_go')
        tick_t = t_go + CHECK_DT * np.arange(int((t_last - t_go) / CHECK_DT) + 1)
        idx = np.array([_recorded_at(rows, rec_t, dt_rec, t - REC_DT) for t in tick_t])
        cmd = rows[idx][:, 65:67]
        start = rows[_recorded_at(rows, rec_t, dt_rec, t_go - REC_DT)]
        arm_dev = float(np.abs(rows[idx][:, 82:89] - start[82:89]).max())
    if len(cmd) < 3 or not np.isfinite(cmd).all():
        return dict(flag=True, reason='commanded posture missing or not finite')
    acc = (cmd[2:] - 2 * cmd[1:-1] + cmd[:-2]) / CHECK_DT ** 2
    vel = (cmd[1:] - cmd[:-1]) / CHECK_DT
    out = dict(mode=mode, samples=int(len(cmd)), t_from=round(float(tick_t[0]), 3), t_to=round(float(tick_t[-1]), 3),
               max_accel_cmd=[round(float(v), 3) for v in np.abs(acc).max(axis=0)],
               max_speed_cmd=[round(float(v), 3) for v in np.abs(vel).max(axis=0)])
    bad = float(np.abs(acc).max()) > CMD_ACCEL_LIMIT
    if mode == 'arm':
        dev = np.abs(cmd[route_mask] - expect) if route_mask.any() else np.zeros((1, 7))    # a cut before the first route tick has no deviation to judge
        out['max_dev_mrad'] = [round(float(v) * 1e3, 3) for v in dev.max(axis=0)]
        bad = bad or float(dev.max()) > CMD_DEV_LIMIT
        out['reason'] = 'accel %.2f rad/s^2 (limit %.1f), deviation %.3f mrad (limit %.1f)' % (
            float(np.abs(acc).max()), CMD_ACCEL_LIMIT, float(dev.max()) * 1e3, CMD_DEV_LIMIT * 1e3)
    else:
        out['max_dev_mrad'] = 'not evaluable (per-row stops, no fixed route clock)' if stops else 'no stops'
        if stops:
            bad = True                                   # coordinator (Dec 22): per-row stops count as a deviation from the file
        out['held_arm_dev_mrad'] = round(arm_dev * 1e3, 3)
        out['reason'] = '%swaist accel %.2f rad/s^2 (limit %.1f); held arm %.3f mrad' % (
            'per-row stops count as deviation; ' if stops else '', float(np.abs(acc).max()), CMD_ACCEL_LIMIT, arm_dev * 1e3)
    out['flag'] = bool(bad)
    return out

CAND_SPEED_MAX = 0.45           # S0-9: joint speed limit used to choose the times (job limit 0.5 rad/s, margin)
CAND_ACC_MAX = 1.8              # S0-9: acceleration limit used to choose the times (job limit 2 rad/s^2, margin)
CAND_HOLD_S = 10.0              # S0-9: hold after the lead and at the end (job: 10 s each)
CAND_ROUTE_MIN_T = 20.0
CAND_ROUTE_MAX_T = 60.0
CAND_F_SPEED_MAX = 0.5          # S0-9 CAND-F: the job limits (rad/s, rad/s^2); the route is built at a margin below them
CAND_F_ACC_MAX = 2.0
CAND_F_SPEED_MAX_JOB = 0.5
CAND_F_ACC_MAX_JOB = 2.0
CAND_F_MARGIN = 0.95
CAND_F_ROUTE_S = 8.0            # target route time (s)
CAND_F_SMOOTH_S = 0.1           # Gaussian smoothing of the path speed in time (s)
CAND_F_RAMP_S = 0.5             # start and end ramp of the CAND-F speed (s)


def _minjerk(u):
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


def _limits(Z, dt=CHECK_DT):
    v = np.abs(np.diff(Z, axis=0)) / dt
    a = np.abs(np.diff(Z, 2, axis=0)) / dt ** 2
    return float(v.max()), float(a.max())


CONTACT_STOP_N = 5.0            # S0-9: robot, hand or part contact with the rack above this normal force stops the run (contact)
COP_EVERY = 10                  # S0-9: monitor log every 10 ticks (10 ms)


class CandMonitor:
    """S0-9 evaluation monitor (not used by the policy). Stops the segment at any robot, hand or part contact with the rack
    above CONTACT_STOP_N (reported as contact, not as a balance failure). Logs every COP_EVERY ticks: centre of pressure of
    the foot contacts, its margin to the convex hull of the foot contact points (positive inside), the total normal force,
    and the hip and ankle actuator torque share of the limit (max over the joints)."""
    HIP = (0, 1, 2, 6, 7, 8)
    ANKLE = (4, 5, 10, 11)

    def __init__(self, bench):
        from .unloaded import sonic as _sonic
        self.m = bench.m
        self.limit = np.asarray(bench.limit, float)
        self.leg_ids = np.array([int(self.m.actuator(n).id) for n in _sonic.NAMES[:12]])
        self.stop = None
        self.part_rack_exempt = False      # S0-13: set at the start of the release opening (part on the rack is not a stop then)
        self.log = []
        self.feet_log = []                  # S0-9e: per foot, every COP_EVERY ticks
        self.k = 0
        self.f = np.zeros(6)
        from .insert_bench import RACK_BODIES

    def __call__(self, bench, d, rec):
        import mujoco as mj
        from .insert_bench import classify
        from scipy.spatial import ConvexHull
        m = self.m
        self.k += 1
        pts, fz_tot, cop_num = [], 0.0, np.zeros(2)
        feet = {'L': [], 'R': []}                 # per foot: (point, world force, world torque, normal force, friction use)
        fsum, pair_max, f_max = 0.0, None, 0.0
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist > 0:
                continue
            k1, k2 = classify(m, c.geom1), classify(m, c.geom2)
            kinds = {k1, k2}
            mj.mj_contactForce(m, d, i, self.f)
            fn = abs(float(self.f[0]))
            if 'rack' in kinds and (kinds & {'robot', 'hand', 'part'}) and not (self.part_rack_exempt and kinds <= {'rack', 'part'}):
                fsum += fn                                     # the limit is on the total rack force of the tick
                if fn > f_max:
                    f_max, pair_max = fn, sorted([bench.name(c.geom1), bench.name(c.geom2)])
            if 'floor' in kinds and 'robot' in kinds:
                rob = c.geom2 if k1 == 'floor' else c.geom1
                if 'ankle_roll' in m.body(m.geom_bodyid[rob]).name:
                    pts.append(np.asarray(c.pos[:2], float))
                    fz_tot += fn
                    cop_num += fn * np.asarray(c.pos[:2], float)
                    R = np.asarray(c.frame, float).reshape(3, 3)            # rows: normal, tangent 1, tangent 2
                    sg = 1.0 if k1 == 'floor' else -1.0                    # force on the foot from the floor (floor geom1 = +1)
                    Fw = sg * (self.f[0] * R[0] + self.f[1] * R[1] + self.f[2] * R[2])
                    Tw = sg * (self.f[3] * R[0] + self.f[4] * R[1] + self.f[5] * R[2])
                    mu = float(c.friction[0]) if c.friction[0] > 0 else float('nan')
                    ft = float(np.hypot(self.f[1], self.f[2]))
                    side = 'L' if m.body(m.geom_bodyid[rob]).name.startswith('left') else 'R'
                    feet[side].append((np.asarray(c.pos, float), Fw, Tw, fn, ft / (mu * fn) if fn > 1e-6 and mu == mu else 0.0, ft))
        if fsum > CONTACT_STOP_N:
            self.stop = dict(t=round(float(d.time), 3), pair_max_force=pair_max, total_rack_force_N=round(fsum, 2))
            return True
        if self.k % COP_EVERY == 0:
            cop = cop_num / fz_tot if fz_tot > 1e-6 else np.array([np.nan, np.nan])
            margin = float('nan')
            P = np.unique(np.round(np.array(pts), 6), axis=0) if pts else np.zeros((0, 2))
            if fz_tot > 1e-6 and len(P) >= 3:
                try:
                    hull = ConvexHull(P)
                    V = P[hull.vertices]
                    ed = np.roll(V, -1, axis=0) - V
                    rel = cop[None, :] - V
                    cr = ed[:, 0] * rel[:, 1] - ed[:, 1] * rel[:, 0]
                    margin = float(np.min(cr / np.linalg.norm(ed, axis=1)))
                except Exception:
                    margin = float('nan')
            qv = np.abs(d.ctrl[self.leg_ids]) / np.maximum(self.limit[self.leg_ids], 1e-9)
            hip = float(qv[list(self.HIP)].max()); ank = float(qv[list(self.ANKLE)].max())
            self.log.append([round(float(d.time), 3), [round(float(cop[0]), 4), round(float(cop[1]), 4)],
                             round(fz_tot, 2), round(margin, 4), round(hip, 3), round(ank, 3)])
            try:
                row = [round(float(d.time), 3)]
                for side in ('L', 'R'):
                    items = feet[side]
                    fn_s = sum(it[3] for it in items)
                    if fn_s > 1e-6:
                        cop_s = sum(it[3] * it[0][:2] for it in items) / fn_s
                        Mz = sum(float((it[0][:2] - cop_s)[0] * it[1][1] - (it[0][:2] - cop_s)[1] * it[1][0] + it[2][2]) for it in items)
                        fr_pt = max(it[4] for it in items)                 # worst contact point
                        tan_tot = sum(it[5] for it in items)               # total tangential force of the foot (per contact sum)
                        row += [round(fn_s, 2), [round(float(cop_s[0]), 4), round(float(cop_s[1]), 4)], round(Mz, 4), round(fr_pt, 4),
                                round(tan_tot / max(fn_s, 1e-9), 4)]        # last column: total tangential over total normal force
                    else:
                        row += [0.0, None, None, None, None]
                self.feet_log.append(row)
            except Exception as e:
                self.feet_log.append([round(float(d.time), 3), 'error: %r' % (e,)])
        return False


def part_held_whole_run(rows, contacts, drift_m=0.02, z_drop_m=0.05, loss_s=0.1, ref_s=0.2):
    """S0-12 (split, fixed after review 23 Dec). Two fields over the WHOLE recorded run, and the strict verdict:
    part_lost  = a part contact gap longer than loss_s (contacts column 1 == 0), or the part height below its start height
                 (first ref_s seconds) by more than z_drop_m, or a non-finite part height, or the contact record missing/short.
                 The first time it fired is reported. The gap time is when the gap passes loss_s (contact ended loss_s earlier).
    slip_over_20mm = the wrist-frame position leaves drift_m of its mean over the first ref_s seconds, or is non-finite.
                 The first crossing time is reported.
    part_held (strict) = not part_lost and not slip_over_20mm. Contact column 1 counts any part contact (rack, robot or floor):
                 zero proves a loss, non-zero does not prove a grip. Rotation is not judged (only the part origin in the wrist frame).
    rows: recorder rows (t, wrist 139:142, wrist quat wxyz 142:146, part 146:149, part quat 149:153; height = col 148).
    contacts: per tick (t, part contact count, robot contact count), same length as rows. Returns (held, info)."""
    from scipy.spatial.transform import Rotation as Rot
    rows = np.asarray(rows, float); t = rows[:, 0]
    if rows.ndim != 2 or len(rows) < 2 or not np.isfinite(rows[:, [139, 140, 141, 142, 143, 144, 145, 146, 147, 148]]).all() \
            or np.linalg.norm(rows[:, 142:146], axis=1).min() < 1e-9:
        return False, dict(part_lost=True, lost_first_t=None, slip_over_20mm=True, slip_first_t=None, part_held=False,
                           reason='no usable rows (non-finite or zero quaternion); verdict refused', contact_check_ran=False)
    dt = float(np.median(np.diff(t)))
    w = rows[:, 142:146]
    rel = Rot.from_quat(np.column_stack([w[:, 1:4], w[:, 0]])).inv().apply(rows[:, 146:149] - rows[:, 139:142])
    n0 = max(1, int(round(ref_s / dt)))
    ref = rel[:n0].mean(axis=0); z_ref = float(rows[:n0, 148].mean())
    dist = np.linalg.norm(rel - ref, axis=1)
    drift = float(dist.max())
    slip_idx = np.nonzero(~(dist <= drift_m))[0]          # NaN-safe: a NaN distance counts as slip
    slip = bool(slip_idx.size)
    slip_t = float(t[slip_idx[0]]) if slip else None
    z_idx = np.nonzero(~(rows[:, 148] >= z_ref - z_drop_m))[0]   # NaN-safe: a non-finite height counts as lost
    z_drop = float(z_ref - rows[:, 148].min())
    gap_t, loss, lost_gap = None, 0.0, False
    contact_ok = contacts is not None and len(contacts) == len(rows)
    if contact_ok:
        no_c = (np.asarray(contacts, float)[:, 1] <= 0)
        cur = 0
        for k, v in enumerate(no_c):
            cur = cur + 1 if v else 0
            loss = max(loss, cur * dt)
            if cur * dt > loss_s + 1e-9 and gap_t is None:
                gap_t = float(t[k]); lost_gap = True
    lost = bool(lost_gap or z_idx.size or not contact_ok)
    cands = [x for x in (gap_t, float(t[z_idx[0]]) if z_idx.size else None) if x is not None]
    lost_t = min(cands) if cands else None
    held = bool((not lost) and (not slip))
    info = dict(part_lost=lost, lost_first_t=lost_t, slip_over_20mm=slip, slip_first_t=slip_t,
                drift_m=round(drift, 4), z_drop_m=round(z_drop, 4), longest_no_contact_s=round(loss, 3),
                contact_check_ran=bool(contact_ok),
                limits=dict(drift_m=drift_m, z_drop_m=z_drop_m, loss_s=loss_s, ref_s=ref_s), part_held=held)
    return held, info


def start_foot_check(q_start, pelvis_speed_mps, root, z_rest=0.0344, tol=0.002, speed_max=0.02):
    """S0-12g HARD start condition (Dec 22): both ankle roll bodies within tol of the settled rest height z_rest (0.0344 m,
    dock4 row 1201) and pelvis speed below speed_max. Raises RuntimeError (the run is refused before any physics)."""
    import os
    import mujoco as mj
    m = mj.MjModel.from_xml_path(os.path.join(root, 'g1_free.xml')); d = mj.MjData(m)
    d.qpos[:] = np.asarray(q_start, float)[:m.nq]; mj.mj_forward(m, d)
    z = {n: float(d.xpos[m.body(n).id][2]) for n in ('left_ankle_roll_link', 'right_ankle_roll_link')}
    sp = None if pelvis_speed_mps is None else float(pelvis_speed_mps)
    bad = [n for n, zz in z.items() if not (abs(zz - z_rest) <= tol)]
    if bad or sp is None or not (np.isfinite(sp) and 0.0 <= sp < speed_max):
        raise RuntimeError('START FOOT CHECK FAILED: ankle z %s (rest %.4f, tol %.3f), pelvis speed %s (limit %.3f): start refused'
                           % ({k: round(v, 4) for k, v in z.items()}, z_rest, tol, sp, speed_max))
    return dict(ankle_z=z, z_rest=z_rest, tol=tol, pelvis_speed_mps=sp, speed_max=speed_max, ok=True)


def cand_stance(route):
    """S0-9: the route's own stance (base x, y, heading) for the start pose of the CAND modes."""
    return (float(route['base_x']), float(route['base_y'])), float(np.degrees(float(route['heading'])))


def _topp_profile(k, Y, vmax, amax, N=4001):
    """S0-9 CAND-F: time-optimal speed along the path parameter (knot index) under joint speed and acceleration caps.
    Returns (P grid, sd (knots/s), T_star (s)). Joints with zero path speed bound the speed through their acceleration."""
    from scipy.interpolate import PchipInterpolator
    f = PchipInterpolator(k, Y, axis=0)
    P = np.linspace(k[0], k[-1], N); h = P[1] - P[0]
    qp, qpp = f.derivative(1)(P), f.derivative(2)(P)
    mq = np.abs(qp) > 1e-12
    with np.errstate(divide='ignore', invalid='ignore'):
        A = np.min(np.where(mq, (vmax / np.maximum(np.abs(qp), 1e-12)) ** 2, np.inf), axis=1)
        xq = np.where((~mq) & (np.abs(qpp) > 1e-12), amax / np.maximum(np.abs(qpp), 1e-12), np.inf)
    A = np.minimum(np.minimum(A, xq.min(axis=1)), 1e4)
    def lohi(i, x):                               # allowed d(sd^2)/dp at grid i for sd^2 = x: |qp*0.5*x' + qpp*x| <= amax
        q = np.where(mq[i], qp[i], 1.0)
        a = 2.0 * (-amax - qpp[i] * x) / q
        b = 2.0 * (amax - qpp[i] * x) / q
        lo = np.where(qp[i] >= 0, a, b); hi = np.where(qp[i] >= 0, b, a)
        return np.where(mq[i], lo, -np.inf).max(), np.where(mq[i], hi, np.inf).min()
    x = np.zeros(N)
    for i in range(N - 1):                        # forward: maximal acceleration
        _, hi = lohi(i, x[i])
        x[i + 1] = min(A[i + 1], x[i] + h * max(hi, 0.0))
    x[-1] = 0.0
    for i in range(N - 2, -1, -1):                # backward: decelerate to rest at the end
        lo, _ = lohi(i + 1, x[i + 1])
        x[i] = max(min(x[i], A[i], x[i + 1] - h * lo), 0.0)
    x[0] = 0.0
    sd = np.sqrt(x)
    seg = h / np.maximum((sd[1:] + sd[:-1]) / 2, 1e-9)
    return P, sd, float(np.sum(seg))


def cand_route_topp(route, vmax=CAND_F_SPEED_MAX, amax=CAND_F_ACC_MAX, T_target=CAND_F_ROUTE_S, dt=CHECK_DT,
                    sig_s=CAND_F_SMOOTH_S, margin=CAND_F_MARGIN):
    """S0-9 CAND-F route: the same knot route, time-optimal under the joint caps (at margin), stretched to T_target, the
    path speed smoothed in time (zero at both ends) and slowed locally wherever a cap is exceeded. Returns (Z (N,8), info)."""
    from scipy.interpolate import PchipInterpolator
    from scipy.ndimage import gaussian_filter1d
    k = np.asarray(route['knot'], float)
    Y = np.column_stack([np.asarray(route['arm'], float), np.asarray(route['waist_yaw'], float)])
    f = PchipInterpolator(k, Y, axis=0)
    P, sd, T_star = _topp_profile(k, Y, vmax * margin, amax * margin)
    T = max(T_target, T_star)
    seg = (P[1] - P[0]) / np.maximum((sd[1:] + sd[:-1]) / 2, 1e-9)
    t_nodes = np.concatenate([[0.0], np.cumsum(seg)]) * (T / T_star)
    n = int(round(T / dt)) + 1
    tt = dt * np.arange(n)
    v = np.interp(tt, t_nodes, sd) * (T_star / T)
    v = gaussian_filter1d(v, sig_s / dt, mode='constant', cval=0.0)
    # smooth start and end: the speed ramps from zero over CAND_F_RAMP_S at both ends (half-cosine, continuous acceleration)
    nr = int(round(CAND_F_RAMP_S / dt))
    ramp = 0.5 * (1.0 - np.cos(np.pi * np.arange(nr + 1) / nr))
    v[:nr + 1] *= ramp; v[-nr - 1:] *= ramp[::-1]
    L = k[-1] - k[0]
    def build(v):
        p = np.concatenate([[0.0], np.cumsum((v[1:] + v[:-1]) / 2) * dt])
        return f(k[0] + L * p / p[-1])                    # ends exactly at the last knot
    it = 0
    for it in range(400):
        Z = build(v)
        vj = np.abs(np.diff(Z, axis=0)) / dt; aj = np.abs(np.diff(Z, 2, axis=0)) / dt ** 2
        rt = np.maximum(np.concatenate([vj.max(1), [0.0]]) / vmax, np.concatenate([[0.0], aj.max(1), [0.0]]) / amax)
        if rt.max() <= 0.95:
            break
        c = np.where(rt > 0.95, 0.95 / np.maximum(rt, 1e-9), 1.0)
        v = v * gaussian_filter1d(np.minimum(c, 1.0), 0.05 / dt, mode='nearest')
    Z = build(v)
    v_max, a_max = _limits(Z, dt)
    info = dict(T_star=round(T_star, 3), T_route=round((n - 1) * dt, 3), slow_iters=it, route_speed_max=round(v_max, 4),
                route_accel_max=round(a_max, 4), vmax=vmax, amax=amax, margin=margin, sig_s=sig_s)
    assert v_max <= vmax + 1e-9 and a_max <= amax + 1e-9, 'CAND-F route violates the job limits: %s' % info
    return Z, info


def cand_table_file(traj, q_carry, dt=CHECK_DT, row0_tol=0.001, model=None, limit_margin=0.05, hold_s=None):
    """S0-9e CAND-T: a joined trajectory from the route planner (100 Hz, columns arm 7 + waist yaw, keys 't' (s) and 'q').
    It replaces the lead and the route clocks: holds of CAND_HOLD_S at its first and last rows. Checks (all refuse the file):
    100 Hz grid; finite; row 0 within row0_tol (1 mrad) of the carry posture; every row inside the model joint ranges
    (margin limit_margin rad, when a model is given); the job limits on the whole 5 ms table (holds and joins included).
    Interpolation: C2 cubic spline (continuous acceleration). Returns (Z (N,8) per 5 ms tick, is_hold, info)."""
    from scipy.interpolate import CubicSpline
    t = np.asarray(traj['t'], float); q = np.asarray(traj['q'], float)
    assert q.ndim == 2 and q.shape[1] == 8, 'trajectory must have 8 columns (arm 7 + waist yaw)'
    assert np.all(np.isfinite(q)) and np.all(np.diff(t) > 0), 'trajectory must be finite and increasing in time'
    assert np.allclose(np.diff(t), 0.01, atol=1e-6), 'trajectory must be on a 100 Hz grid'
    q0 = np.concatenate([np.asarray(q_carry[29:36], float), [float(q_carry[12])]])
    row0_diff = float(np.max(np.abs(q[0] - q0)))
    assert row0_diff <= row0_tol, 'trajectory row 0 is %.4f rad from the carry posture (limit %.4f)' % (row0_diff, row0_tol)
    if model is not None:                                          # joint ranges of the 8 columns (right arm, waist yaw)
        names = sensed_joint_names(model)
        cols = [29 + k for k in range(7)] + [12]
        lo = np.array([model.jnt_range[model.joint(names[c]).id][0] + limit_margin for c in cols])
        hi = np.array([model.jnt_range[model.joint(names[c]).id][1] - limit_margin for c in cols])
        bad = np.where((q < lo) | (q > hi))
        assert bad[0].size == 0, 'trajectory leaves the joint ranges (margin %.2f rad): row %d column %d' % (limit_margin, bad[0][0], bad[1][0])
    tt = dt * np.arange(int(round((t[-1] - t[0]) / dt)) + 1)
    Zr = CubicSpline(t, q, axis=0, bc_type='not-a-knot')(t[0] + tt)
    hold_s = CAND_HOLD_S if hold_s is None else float(hold_s)     # S0-12l: joined tables may run without holds (0.0)
    n_hold = int(round(hold_s / dt))
    if n_hold == 0:                                              # no holds: the joined table itself must start and end at rest
        v_ends = [float(np.max(np.abs(np.gradient(Zr, dt, axis=0)[k]))) for k in (0, -1)]
        assert max(v_ends) <= 1e-3, 'joined table starts or ends moving without holds (speed %.4f rad/s)' % max(v_ends)
    Z = np.concatenate([np.repeat(Zr[:1], n_hold, axis=0), Zr, np.repeat(Zr[-1:], n_hold, axis=0)])
    is_hold = np.concatenate([np.ones(n_hold, bool), np.zeros(len(Zr), bool), np.ones(n_hold, bool)])
    v_max, a_max = _limits(Z, dt)                                  # whole table: holds, joins and the route
    assert v_max <= CAND_F_SPEED_MAX_JOB + 1e-9 and a_max <= CAND_F_ACC_MAX_JOB + 1e-9, 'table violates the job limits: speed %.4f accel %.4f' % (v_max, a_max)
    info = dict(route_law='file', traj_s=round(float(t[-1] - t[0]), 3), traj_hz=100, row0_diff_rad=round(row0_diff, 6),
                hold_s=hold_s, table_s=round((len(Z) - 1) * dt, 3), speed_max=round(v_max, 4), accel_max=round(a_max, 4),
                joint_range_checked=model is not None)
    return Z, is_hold, info


def cand_table(route, q_carry, dt=CHECK_DT, route_law='minjerk'):
    """S0-9 candidate route: the knot route (arm 7 + waist yaw per knot, PCHIP over the knot index) on a minimum-jerk
    clock; the lead from the carry posture to route row 0 (minimum-jerk, same limits); holds of CAND_HOLD_S at the lead's
    end and at the route's end. Returns (Z (N,8): arm7 + waist yaw per 5 ms tick, is_hold (N,), info dict)."""
    from scipy.interpolate import PchipInterpolator
    k = np.asarray(route['knot'], float)
    Y = np.column_stack([np.asarray(route['arm'], float), np.asarray(route['waist_yaw'], float)])
    assert np.all(np.diff(k) > 0), 'knots must increase'
    f = PchipInterpolator(k, Y, axis=0)
    def route_traj(T):
        t = dt * np.arange(int(round(T / dt)) + 1)
        return f(k[0] + (k[-1] - k[0]) * _minjerk(np.clip(t / T, 0, 1)))
    if route_law == 'topp':                               # CAND-F
        Zr, topp_info = cand_route_topp(route, dt=dt)
        T_r = topp_info['T_route']
    else:
        T_r = None
        for T in np.arange(CAND_ROUTE_MIN_T, CAND_ROUTE_MAX_T + 1e-9, 1.0):
            Zr = route_traj(T)
            if max(_limits(Zr)[0], 0) <= CAND_SPEED_MAX and _limits(Zr)[1] <= CAND_ACC_MAX:
                T_r = float(T)
                break
        assert T_r is not None, 'no route duration meets the speed and acceleration limits'
        Zr = route_traj(T_r)
        topp_info = None
    q0 = np.concatenate([np.asarray(q_carry[29:36], float), [float(q_carry[12])]])
    def lead_traj(T):
        t = dt * np.arange(int(round(T / dt)) + 1)
        u = np.clip(t / T, 0, 1)
        return q0[None, :] + _minjerk(u)[:, None] * (Y[0] - q0)[None, :]
    T_l = None
    for T in np.arange(3.0, 30.0 + 1e-9, 0.5):
        Zl = lead_traj(T)
        if _limits(Zl)[0] <= CAND_SPEED_MAX and _limits(Zl)[1] <= CAND_ACC_MAX:
            T_l = float(T)
            break
    assert T_l is not None, 'no lead duration meets the speed and acceleration limits'
    Zl = lead_traj(T_l)
    n_hold = int(round(CAND_HOLD_S / dt))
    parts = [Zl, np.repeat(Zl[-1:], n_hold, axis=0), Zr[1:], np.repeat(Zr[-1:], n_hold, axis=0)]
    flags = [np.zeros(len(Zl), bool), np.ones(n_hold, bool), np.zeros(len(Zr) - 1, bool), np.ones(n_hold, bool)]
    Z = np.concatenate(parts)
    is_hold = np.concatenate(flags)
    v_max, a_max = _limits(Z, dt)
    info = dict(T_route=T_r, T_lead=T_l, hold_s=CAND_HOLD_S, lead_ticks=len(Zl), route_ticks=len(Zr) - 1,
                table_s=round((len(Z) - 1) * dt, 3), speed_max=round(v_max, 4), accel_max=round(a_max, 4),
                lead_from=[round(float(x), 4) for x in q0], row0=[round(float(x), 4) for x in Y[0]])
    if route_law == 'topp':
        info['route_law'] = 'topp'; info['topp'] = topp_info
        assert v_max <= CAND_F_SPEED_MAX_JOB + 1e-9 and a_max <= CAND_F_ACC_MAX_JOB + 1e-9, 'table violates the job limits: speed %.4f accel %.4f' % (v_max, a_max)
    else:
        info['route_law'] = 'minjerk'
        assert v_max <= CAND_SPEED_MAX + 1e-9 and a_max <= CAND_ACC_MAX + 1e-9, 'table violates the limits'
    return Z, is_hold, info


def cand_control_table(Z, is_hold, q_carry):
    """Control run (S0-9): arm and waist held in the carry posture for the same time and flags."""
    carry = np.concatenate([np.asarray(q_carry[29:36], float), [float(q_carry[12])]])
    return np.repeat(carry[None, :], len(Z), axis=0), is_hold.copy()


def cand_segments(planner, model, q43_start, Z, is_hold, base7, closed7, B):
    """Segments for the candidate table (one row per 5 ms tick). Non-hold stretches are 'LIN' segments (linear time),
    holds are 'HOLD' segments of identical rows. Waist roll and pitch stay at the carry values."""
    order = planner.arm.order
    w_roll, w_pitch = float(q43_start[13]), float(q43_start[14])
    def row(z):
        q43 = B.posture_q(q43_start, z[:7], np.array([z[7], w_roll, w_pitch]), closed7)
        q50 = np.concatenate([np.asarray(base7, float), q43])
        return q43[order], B.static_ff(model, q50, order, B._part_w(planner, q50))
    N = len(Z)
    blocks = []
    a0 = 0
    for k in range(1, N + 1):
        if k == N or is_hold[k] != is_hold[a0]:
            blocks.append((a0, k - 1, bool(is_hold[a0])))
            a0 = k
    segs = []
    for lo_i, hi_i, hold in blocks:
        if hold:
            ra = row(Z[lo_i]); n = hi_i - lo_i
            segs.append(('HOLD at tick %d for %.3f s' % (lo_i, n * CHECK_DT), n * CHECK_DT,
                         np.vstack([ra[0]] * 2), np.vstack([ra[1]] * 2)))
        else:
            lo = max(lo_i - 1, 0); hi = min(hi_i + 1, N - 1)
            rows = [row(Z[k]) for k in range(lo, hi + 1)]
            segs.append(('LIN cand ticks %d-%d' % (lo, hi), (hi - lo) * CHECK_DT,
                         np.array([r[0] for r in rows]), np.array([r[1] for r in rows])))
    return segs


def cand_command_check(rows, t_go, Z, stop_t=None):
    """S0-9 command check, from the RECORDED commanded posture (arm cols 82:89, waist yaw col 65), over the whole motion
    (lead, holds, route, end hold). Tick k is the table row Z[k] at t_go + 5 ms * k; the command of tick t is the
    recorder row stamped t - 1 ms. Speed and acceleration of the commanded posture; deviation from the table."""
    rec_t = np.asarray(rows[:, 0], float)
    if len(rec_t) < 10:
        return dict(flag=True, reason='no recorded rows')
    dt_rec = float(np.median(np.diff(rec_t[:2000])))
    n = len(Z)
    if stop_t is not None:
        n = min(n, int(np.floor((stop_t - t_go) / CHECK_DT + 1e-9)) + 1)
    n = max(0, min(n, len(Z)))
    if n < 3:
        return dict(flag=True, reason='fewer than 3 ticks before the cut')
    tick_t = t_go + CHECK_DT * np.arange(n)
    idx = np.clip(np.rint((tick_t - REC_DT - rec_t[0]) / dt_rec).astype(int), 0, len(rec_t) - 1)
    cmd = np.column_stack([rows[idx][:, 82:89], rows[idx][:, 65]])
    if not np.isfinite(cmd).all():
        return dict(flag=True, reason='commanded posture not finite')
    acc = (cmd[2:] - 2 * cmd[1:-1] + cmd[:-2]) / CHECK_DT ** 2
    vel = (cmd[1:] - cmd[:-1]) / CHECK_DT
    dev = np.abs(cmd - Z[:n])
    out = dict(samples=int(n), t_from=round(float(tick_t[0]), 3), t_to=round(float(tick_t[-1]), 3),
               max_accel_cmd=[round(float(v), 3) for v in np.abs(acc).max(axis=0)],
               max_speed_cmd=[round(float(v), 3) for v in np.abs(vel).max(axis=0)],
               max_dev_mrad=[round(float(v) * 1e3, 3) for v in dev.max(axis=0)])
    out['flag'] = bool(float(np.abs(acc).max()) > CMD_ACCEL_LIMIT or float(dev.max()) > CMD_DEV_LIMIT or float(np.abs(vel).max()) > 0.5)
    out['reason'] = 'accel %.2f rad/s^2 (limit %.1f), deviation %.3f mrad (limit %.1f), speed %.3f rad/s (limit 0.5)' % (
        float(np.abs(acc).max()), CMD_ACCEL_LIMIT, float(dev.max()) * 1e3, CMD_DEV_LIMIT * 1e3, float(np.abs(vel).max()))
    if stop_t is None and float(rec_t[-1]) < float(tick_t[-1]) - 2 * dt_rec:
        out['flag'] = True                                   # the recording ends before the last tick: not a complete run
        out['reason'] = 'recording ends at %.3f s before the last tick %.3f s; ' % (float(rec_t[-1]), float(tick_t[-1])) + out['reason']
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
    r = B.check_no_rack(planner, base_s0, [q for _, q in rows], abort_m=(B.RACK_ABORT_M if RACK_ABORT_OVERRIDE_M is None else RACK_ABORT_OVERRIDE_M))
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
    cand_Z = None
    cand_info = None
    cand_mon = None
    route = dict(rows=0)
    rel_settle, rel_marks, rel_info, last_rows, Z_cmd, rel_pre = None, [], None, None, None, None
    if mode not in ('C1', 'C1c'):
        q43_hold = B.sensed43(q_start[:50])
        q43_hold[RIGHT_HAND_SL] = closed
        if mode in CAND_MODES:                               # S0-9: candidate knot route (arm + waist yaw), control = carry
            cr = dict(np.load(CAND_ROUTE_PATH, allow_pickle=True))
            if mode == 'CAND-T':                              # S0-9e: joined trajectory from the planner (100 Hz file)
                Zc, hc, cand_info = cand_table_file(cr, q43_hold, model=planner.m, hold_s=TABLE_HOLD_OVERRIDE_S)
            else:
                Zc, hc, cand_info = cand_table(cr, q43_hold, route_law='topp' if mode == 'CAND-F' else 'minjerk')
            if mode == 'CANDC':
                Zc, hc = cand_control_table(Zc, hc, q43_hold)
            cand_Z = Zc
            cand_info = dict(cand_info, route_path=str(CAND_ROUTE_PATH), route_sha256=__import__('hashlib').sha256(open(CAND_ROUTE_PATH, 'rb').read()).hexdigest())
            segs = cand_segments(planner, planner.m, q43_hold, Zc, hc, base_s0, closed, B)
            if RELEASE_ON:
                _lib = json.loads(Path(LIBRARY).read_text())['candidates']
                _cand = next(c for c in _lib if c['id'] == CANDIDATE)
                _rel = release_post_plan(planner, B, base_s0, q43_hold, Zc, _cand, closed, joint_names=cr.get('joint_names'),
                                         t_join=(None if cr.get('t_join') is None else float(cr['t_join'])))
                segs = segs + [(REL_SETTLE, 0.0, None, None)] + _rel['segs']
                rel_info = _rel['info']
                rel_info['quiet'] = QUIET_THR
                cand_info['release'] = rel_info
                cand_Zw = _rel['Zw']
                rel_pre = dict(tilt=_rel['tilt_rows'], lift=_rel['lift_rows'], z_open=_rel['z_open'])
        elif mode in ('STILL', 'HOLD'):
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
        route = route_checks(planner, base_s0, [sg for sg in segs if sg[2] is not None], B)           # M2: checks for this mode before any physics
    seg_total = sum(float(sg[1]) for sg in segs)
    IB.START_STATE = np.asarray(q_start, float).copy()
    bench = IB.Bench(planner, np.asarray(q_start[:50], float), np.eye(4), base=base_s0)
    if IMPRATIO_OVERRIDE is not None:
        bench.m.opt.impratio = float(IMPRATIO_OVERRIDE)         # diagnostic only (S0-11)
    if mode in CAND_MODES:
        bench.live_ref = True                                    # S0-9: SONIC's arm/waist reference follows the planned posture
        cand_mon = CandMonitor(bench)
        bench.monitor = cand_mon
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
                        (STAND_FIXED_S if mode in FIXED_STAND_MODES else (max(T_LIMIT_S, T_LIMIT_S + C1C_TAIL_S) if mode == 'C1c' else T_LIMIT_S)) + seg_total + (RP.SETTLE_MAX_S if RELEASE_ON else 0.0) + 5.0,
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
            if cand_mon is not None and cand_mon.stop is not None:
                break                                       # S0-9: contact during the stand ends the run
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
                if cand_mon is not None and cand_mon.stop is not None:
                    break                                       # S0-9: contact stop, the rest of the route is not run
                if mode == 'HOLD':                                  # S0-8s: before EVERY segment, cut if a foot moved over 5 mm
                    moved = float(np.max(np.linalg.norm(bench.d.xpos[ankle_ids] - go_ankle, axis=1)))
                    if moved > 0.005:
                        hold_stop = dict(t=round(float(bench.d.time), 3), segment=name, ankle_moved_mm=round(moved * 1e3, 2))
                        break
                if name == REL_SETTLE:
                    rel_marks.append((name, round(float(bench.d.time), 4)))
                    rel_settle = _release_settle(bench, legs, cand_mon, last_rows[0], last_rows[1], QUIET_THR, times, poses)
                    if cand_mon is not None and cand_mon.stop is not None:
                        break
                    continue
                if RELEASE_ON and name in RELEASE_MARKERS:
                    rel_marks.append((name, round(float(bench.d.time), 4)))
                if name == REL_OPEN and cand_mon is not None:
                    cand_mon.part_rack_exempt = True         # the part rests on the rack from here on: part-rack force is not a stop
                bench.run(name, secs, angles, ff, times, poses, linear=name.startswith('LIN '))
                last_rows = (np.asarray(angles, float)[-1], np.asarray(ff, float)[-1])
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
        part_wrist_drift = float(np.linalg.norm(part_wrist_now - (go_snap['part'] if mode in FIXED_STAND_MODES else part_rel0)))   # S0-8f: from arrival (legacy, reported only)
        part_held_run, part_held_info = part_held_whole_run(rows, np.asarray(rec.contacts, float) if len(rec.contacts) else None)   # S0-12: whole run
        part_held_open, part_held_open_info = None, None
        if RELEASE_ON and rel_marks:                                  # S0-13: the loss check stops at the start of the opening (the release is intended)
            _t_open = dict(rel_marks).get(REL_OPEN)
            if _t_open is not None:
                _m = rows[:, 0] < _t_open - 1e-9
                _c = np.asarray(rec.contacts, float) if len(rec.contacts) else None
                part_held_open, part_held_open_info = part_held_whole_run(rows[_m], _c[_m] if _c is not None and len(_c) == len(rows) else None)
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
            expected_end = (t_go + seg_total + (rel_settle['settle_s'] if rel_settle is not None else 0.0)) if mode != 'C1' else float(t[-1])
            if cand_mon is not None and cand_mon.stop is not None:
                expected_end = float(cand_mon.stop['t'])
            if hold_stop is not None:
                expected_end = float(hold_stop['t'])                # S0-8s: a registered cut ends the run there
        cmd_out = None
        try:                                                 # S0-8v: a failing check must not lose run.json
            if mode in CAND_MODES and t_go is not None and cand_Z is not None:
                Z_cmd = cand_Z
                if RELEASE_ON and rel_settle is not None and rel_info is not None:       # commanded arm: table, settle, opening, withdrawal, stand
                    _n = lambda s_: int(round(s_ / CHECK_DT))
                    Z_cmd = release_command_table(cand_Z, rel_settle['settle_s'], rel_pre, cand_Zw)
                cmd_out = cand_command_check(rows, t_go, Z_cmd, stop_t=(None if cand_mon is None or cand_mon.stop is None else float(cand_mon.stop['t'])))
            elif mode in ('STILL', 'HOLD') and t_go is not None:
                t_cut = hold_stop['t'] if hold_stop is not None else None      # the check stops at a registered cut
                cmd_out = command_check(rows, t_go, dict(np.load(STILL_ROUTE, allow_pickle=True)),
                                        holds=[(h, HOLD_S) for h in HOLD_TIMES] if mode == 'HOLD' else (), mode='arm', t_cut=t_cut)
            elif mode in WAIST_AXES and t_go is not None:
                cmd_out = command_check(rows, t_go, None, mode='timed', stops=mode != 'C20')
        except Exception as e:
            cmd_out = dict(flag=True, reason='command check error: %s' % e)
        items = dict(no_controller_fail=fail is None, no_new_warnings=new_warn == 0,
                     settle=bool(settle_xy_max <= SETTLE_BASE_XY_M and settle_yaw_max <= SETTLE_YAW_DEG),
                     heading=heading_drift <= HEADING_LIMIT_DEG, part_held=(part_held_open if (RELEASE_ON and part_held_open is not None) else part_held_run),
                     time_ok=abs(float(t[-1]) - expected_end) < 0.2,
                     finite=bool(len(rec.rows) > 0 and np.isfinite(rows).all()), no_exception=status_error is None,
                     no_fall=not fall)
        if cmd_out is not None:
            items['command'] = not cmd_out['flag']                    # S0-8u: NOT OK: command when the commanded posture is out of spec
        if mode == 'C1c':
            items['schedule_run'] = bool(t_rule is not None and float(t[-1]) >= t_rule + C1C_TAIL_S - 0.2)
        run_status = 'ok' if all(items.values()) else 'NOT OK: ' + ', '.join(k for k, v in items.items() if not v)
        if cand_mon is not None and cand_mon.stop is not None:
            run_status = 'CONTACT (not a balance result): %s' % (cand_mon.stop,)
        rule_note = None if (t_rule is not None or mode == 'C1' or status_error is not None) else (
            'rule not met: schedule not run' if mode == 'C1c' else ('rule not met: motion started at %.1f s (fixed stand)' % STAND_FIXED_S if mode in FIXED_STAND_MODES else 'rule not met: motion started at 30 s'))
        if status_error is not None:
            run_status = 'aborted: ' + status_error
        if cand_mon is not None and cand_mon.stop is not None and cand_Z is not None and t_go is not None:
            kk = int(np.clip(round((cand_mon.stop['t'] - t_go) / CHECK_DT), 0, len(cand_Z) - 1))
            try:                                                 # a failure here must not cost run.json
                if cand_info.get('route_law') == 'file':        # CAND-T: trajectory time only, no knot route
                    tr = float(cand_info['traj_s']); lt = int(round(float(cand_info['hold_s']) / CHECK_DT))
                    u = float(np.clip((kk - lt) * CHECK_DT / tr, 0, 1)); knot = None
                else:
                    tr = cand_info['T_route']; lt = cand_info['lead_ticks'] + int(round(float(cand_info['hold_s']) / CHECK_DT))   # route starts after the lead and the hold
                    u = float(np.clip((kk - lt) * CHECK_DT / tr, 0, 1))
                    cr = dict(np.load(CAND_ROUTE_PATH, allow_pickle=True))
                    k0, kN = float(np.asarray(cr['knot'])[0]), float(np.asarray(cr['knot'])[-1])
                    knot = round(k0 + (kN - k0) * float(_minjerk(u)), 3) if cand_info.get('route_law') != 'topp' else None
                cand_mon.stop['at_contact'] = dict(tick=kk, route_fraction=round(u, 4), knot=knot,
                                                   waist_yaw_rad=round(float(cand_Z[kk, 7]), 4), arm_rad=[round(float(v), 4) for v in cand_Z[kk, :7]])
            except Exception as e:
                cand_mon.stop['at_contact_error'] = repr(e)
            run_status_note = True
        cand_monitor = None if cand_mon is None else dict(contact_stop=cand_mon.stop, samples=len(cand_mon.log), log_every_ms=10, feet_log_columns=['t', 'Fn_L_N', 'cop_L_xy', 'Mz_cop_L_Nm', 'friction_use_worst_point_L', 'tan_over_normal_L', 'Fn_R_N', 'cop_R_xy', 'Mz_cop_R_Nm', 'friction_use_worst_point_R', 'tan_over_normal_R'], feet_log=(cand_mon.feet_log if cand_mon is not None else None), log_columns=['t', 'cop_xy', 'foot_normal_N', 'cop_margin_m', 'hip_share_max', 'ankle_share_max'], log=cand_mon.log)
        rel_block = None
        if RELEASE_ON:
            try:
                _rel_eval = release_evaluation(bench, planner, rows, rel_marks, float(t[-1]), IB.dest_slots(ROOT)['D01'], IB.dest_slots(ROOT),
                                               robot_touching=bool(bench.contacts()['part_robot'] > 0), warnings=new_warn)
            except Exception as e:
                _rel_eval = dict(error='%s: %s' % (type(e).__name__, e))
            rel_block = dict(order=RELEASE_ORDER, quiet=QUIET_THR, settle=rel_settle, marks=rel_marks, plan=rel_info,
                             part_held_until_open_start=part_held_open, part_held_until_open_start_info=part_held_open_info,
                             evaluation=_rel_eval)
        summary = dict(mode=mode, cand_monitor=cand_monitor, cand=cand_info, release=rel_block, command_check=cmd_out, hold_test=dict(times=list(HOLD_TIMES), hold_s=HOLD_S, stop=hold_stop) if mode == 'HOLD' else None, c1c_reference=list(ref_log), store=str(run_dir.parent), rows=int(len(rows)), t_end=round(float(t[-1]), 3),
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
                       part_wrist_drift_m=round(part_wrist_drift, 4), part_held_whole_run=part_held_info, impratio=float(bench.m.opt.impratio), new_warnings=new_warn,
                       controller_fail=None if fail is None else str(fail), part_finger_contacts=checks,
                       right_finger_torque_peak=[round(float(v), 4) for v in np.max(np.abs(ctrl_m[:, fin_motor]), axis=0)],
                       inhand_input_error=input_error, env_trim=env, stand_ref='hold (test condition)', stand_range_m=1.40,
                       heading_hold=dict(on=bool(heading_hold), held_yaw_deg=None if hh_value is None else round(float(np.degrees(hh_value)), 4), offset_deg=float(hold_offset_deg)),
                       left_thumb='folded (fold start state)', unreviewed=True)
        (run_dir / 'run.json').write_text(json.dumps(summary, indent=1, default=float))
        print('RUN', json.dumps({k: summary[k] for k in ('mode', 'rows', 't_end', 'run_status', 'rule')}, default=float), flush=True)
        guard_imports(verbose=False)
    return summary


REL_SETTLE = 'RELEASE SETTLE'          # marker (no motion): the quiet settle runs here
REL_OPEN = 'LIN release open'          # hand opening, linear rows (fingers only; arm held at the table end)
REL_WITHDRAW = 'LIN release withdraw'  # withdrawal: the table reversed, retimed (linear rows, 5 ms)
REL_STAND = 'HOLD release stand'       # final stand (END_STAND_S)
REL_TILT = 'LIN release tilt'          # S0-13 option: tilt toward the rest lean (fingers closed), before the opening
REL_LIFT = 'LIN release lift'          # S0-13 option: lift of the hand (fingers open), before the withdrawal
RELEASE_MARKERS = (REL_SETTLE, REL_TILT, REL_OPEN, REL_LIFT, REL_WITHDRAW, REL_STAND)


def _hand_front_x(m, d, hand_geoms, q50):
    """Forward-most (largest world x) point of the hand geoms at posture q50, from each geom's bounding box (conservative:
    the box can only overstate the extent). Uses the bench model's collision geoms as given by the planner."""
    import mujoco as mj
    d.qpos[:50] = q50
    mj.mj_kinematics(m, d)
    best = -np.inf
    for g in hand_geoms:
        R = np.asarray(d.geom_xmat[g], float).reshape(3, 3)
        c = np.asarray(d.geom_xpos[g], float) + R @ np.asarray(m.geom_aabb[g, :3], float)
        ext = float(np.abs(R[0]) @ np.asarray(m.geom_aabb[g, 3:], float))
        best = max(best, float(c[0]) + ext)
    return best


def release_post_plan(planner, B, base7, q43_start, Z, cand, closed7, joint_names=None, t_join=None):
    """Pure plan after the table (no physics): the finger opening rows, the withdrawal (the table reversed from its end
    until the forward-most hand geom is at x <= WITHDRAW_X_M, retimed under the per-joint limits) and the final stand.
    Returns dict(segs=[(name, secs, angles, ff)...], Zw=withdraw table (5 ms), info=dict)."""
    import mujoco as mj
    m = planner.m
    order = planner.arm.order
    names = list(planner.arm.fingers)
    sn = sensed_joint_names(m)
    want = [sn[29 + k] for k in range(7)] + [sn[12]]
    if joint_names is not None and [str(v) for v in joint_names] != want:
        raise ValueError('trajectory joint names %s do not match the model %s' % ([str(v) for v in joint_names], want))
    close = np.asarray(planner.closed_posture(cand), float)
    opened = np.asarray(planner.arm.fingers_q(cand['open']), float)
    if RELEASE_FINGER_OPEN == 'per-finger':
        target = RP.per_finger_targets(names, close, opened)
    else:
        target = close + RP.OPEN_FRAC * (opened - close)
    # the margin rule (RP.JOINT_MARGIN_RAD) applies to the uniform opening. The per-finger series setting opens the index to
    # the library posture, 0.014 rad from its lower limit (planner range); there only the physical range is required.
    open_margin = RP.JOINT_MARGIN_RAD
    for n_, v in zip(names, target):
        lo, hi = m.jnt_range[m.joint(n_).id]
        open_margin = RP.JOINT_MARGIN_RAD if not (RELEASE_FINGER_OPEN == 'per-finger' and 'index' in n_) else 0.0
        if not (lo + open_margin - 1e-9 <= v <= hi - open_margin + 1e-9):
            raise ValueError('finger %s opening target %.4f is inside the joint margin (%.4f, %.4f)' % (n_, v, lo, hi))
    thumb = np.array(['thumb' in n_ for n_ in names])
    Z = np.asarray(Z, float)
    def posture(z, closed_sensed):
        return B.posture_q(q43_start, z[:7], np.array([z[7], q43_start[13], q43_start[14]]), closed_sensed)
    def q50_of(q43):
        return np.concatenate([np.asarray(base7, float), q43])
    closed_close = B.closed_hand_sensed(planner, dict(zip(names, close)))
    closed_open = B.closed_hand_sensed(planner, dict(zip(names, target)))
    # 1b (option) tilt toward the rest lean about the lower edge, fingers closed, wrist by IK; the part is held
    tilt_rows = np.zeros((0, 8))
    T_last = Z[-1]
    if RELEASE_TILT_DEG > 0.0:
        q_end = q50_of(posture(Z[-1], closed_close))
        T_part = planner._part_pose(q_end)
        tilt_rows, tilt_info = _tilt_z(planner, q_end, T_part, RELEASE_TILT_DEG)
        T_last = tilt_rows[-1].copy()
        tilt_info['tilt_s'] = round(tilt_rows.shape[0] * CHECK_DT, 3)
        tilt_info['acc_max'] = round(row_accel_max(np.vstack([Z[-1][None, :], tilt_rows])), 4)
    tilt_seg_angles = None
    if tilt_rows.shape[0]:
        tilt_seg_angles = np.vstack([Z[-1][None, :], tilt_rows])
    # 2 opening: fingers from the closure to the target, the arm held at the table end (or the tilt); part weight ramps to zero
    open_ang, open_ff = [], []
    for u in np.linspace(0., 1., RP.OPEN_ROWS):
        uf = RP.finger_release_fractions(RP.smoothstep(u), thumb, RELEASE_ORDER)
        qf = close + (target - close) * uf
        q43 = posture(T_last, B.closed_hand_sensed(planner, dict(zip(names, qf))))
        q50 = q50_of(q43)
        open_ang.append(q43[order]); open_ff.append(B.static_ff(m, q50, order, B._part_w(planner, q50) * (1. - u)))
    # 2b (option) lift of the hand before the withdrawal (fingers open, part weight already zero)
    lift_rows = np.zeros((0, 8))
    z_wd_start = T_last
    if RELEASE_LIFT_M > 0.0:
        q_open = q50_of(posture(T_last, closed_open))
        T_part_o = planner._part_pose(q_open)
        T_lift = T_part_o.copy(); T_lift[2, 3] += RELEASE_LIFT_M
        z_lift, lift_info, _q_lift = _pose_z(planner, q_open, T_lift)
        for dur in LIFT_DURATIONS_S:
            lift_rows = RP.smooth_rows(T_last, z_lift, int(round(dur / CHECK_DT)))
            if row_accel_max(np.vstack([T_last[None, :], lift_rows])) <= ACC_MAX_RAD_S2:
                break
        else:
            raise ValueError('release lift: joint acceleration above %.1f rad/s^2 for every duration' % ACC_MAX_RAD_S2)
        lift_info = dict(lift_info, lift_s=round(lift_rows.shape[0] * CHECK_DT, 3), acc_max=round(row_accel_max(np.vstack([T_last[None, :], lift_rows])), 4))
        z_wd_start = z_lift
    d = mj.MjData(m)
    fx = np.array([_hand_front_x(m, d, planner.hand_geoms, q50_of(posture(z, closed_open))) for z in Z])
    ok = np.where(fx <= RP.WITHDRAW_X_M)[0]
    if ok.size == 0:
        raise ValueError('the hand never reaches x <= %.3f m on the table (min %.4f)' % (RP.WITHDRAW_X_M, float(fx.min())))
    k_cut = int(ok.max())
    Y = Z[k_cut:][::-1].copy()
    off = np.asarray(z_wd_start, float) - np.asarray(Z[-1], float)
    hold_info = None
    if np.any(np.abs(off) > 0.0):
        # the release left the arm at the tilt or the lift. The offset is held (no return to the table end) until the hand
        # is HOLD_CLEAR_MM from the released part, then faded out over as many rows as the release profile took.
        T_rel0 = planner._part_pose(q50_of(posture(T_last, closed_open)))
        Yf = Y + off[None, :]
        # every lift row (part released at T_rel0) is checked too: the hand must stay HOLD_MIN_MM clear while it rises
        c_lift = [_hand_part_mm(planner, q50_of(posture(z, closed_open)), T_rel0) for z in lift_rows[::1]] if lift_rows.shape[0] else []
        if c_lift and min(c_lift) < HOLD_MIN_MM:
            raise ValueError('release lift: hand within %.2f mm of the released part (need %.1f)' % (min(c_lift), HOLD_MIN_MM))
        c_full = [_hand_part_mm(planner, q50_of(posture(Yf[j], closed_open)), T_rel0) for j in range(len(Y))]
        hit = [j for j, c in enumerate(c_full) if c >= HOLD_CLEAR_MM]
        if not hit:
            raise ValueError('release offset: the hand does not clear the released part by %.1f mm while the offset is held '
                             '(max %.2f mm over the withdrawal)' % (HOLD_CLEAR_MM, max(c_full)))
        j_hold = hit[0]
        n_rel = max(2, int(round(max(tilt_rows.shape[0], lift_rows.shape[0]) * 1.0)))
        n_fade = min(n_rel, Y.shape[0] - 1 - j_hold)
        if n_fade < 1:
            raise ValueError('release offset: the hold row %d is the last withdrawal row; no room to fade the offset' % j_hold)
        w = np.ones(len(Y))
        if n_fade > 0:
            idx = np.arange(1, n_fade + 1)
            w[j_hold + 1:j_hold + 1 + n_fade] = 1.0 - RP.smoothstep(idx / float(n_fade))
        w[j_hold + 1 + max(n_fade, 0):] = 0.0
        Y = Y + w[:, None] * off[None, :]
        hold_info = dict(hold_row=int(j_hold), fade_rows=int(n_fade),
                         clear_at_hold_mm=round(float(c_full[j_hold]), 3))
        # the blended withdrawal (every row) must keep the hand clear of the released part
        c_blend = [_hand_part_mm(planner, q50_of(posture(Y[j], closed_open)), T_rel0) for j in range(len(Y))]
        if min(c_blend) < HOLD_MIN_MM:
            raise ValueError('release withdrawal: hand within %.2f mm of the released part after blending (need %.1f)'
                             % (min(c_blend), HOLD_MIN_MM))
        hold_info['blend_min_mm'] = round(float(min(c_blend)), 3)
    if len(Y) >= 2:
        Zw, winfo = cand_route_topp(dict(knot=np.arange(len(Y), dtype=float), arm=Y[:, :7], waist_yaw=Y[:, 7]),
                                    vmax=RP.WITHDRAW_VMAX, amax=RP.WITHDRAW_AMAX, T_target=0.0)
    else:
        Zw, winfo = Y.copy(), dict(T_route=0.0, topp=None)
    wd_ang, wd_ff = [], []
    for z in Zw:
        q50 = q50_of(posture(z, closed_open))
        wd_ang.append(posture(z, closed_open)[order]); wd_ff.append(B.static_ff(m, q50, order, None))
    # report only: signed hand-to-part distance with the part fixed at its released pose, along the withdrawal (every 10th row)
    from trimstack.insert_plan import PART_QUERY_M
    T_rel = planner._part_pose(q50_of(posture(T_last, closed_open)))
    hp_min, hp_row = np.inf, None
    for i_w in range(0, len(Zw), 10):
        qz_ = q50_of(posture(Zw[i_w], closed_open))
        planner.arm.d.qpos[:50] = qz_
        mj.mj_kinematics(m, planner.arm.d)
        dh = 1e3 * planner._pieces_dist(planner.arm.d, planner.hand_geoms, PART_QUERY_M, (T_rel[:3, 3].copy(), T_rel[:3, :3].copy()))[0]
        if dh < hp_min:
            hp_min, hp_row = float(dh), i_w
    segs = []
    if tilt_seg_angles is not None:
        tilt_ang, tilt_ff = [], []
        for z in tilt_seg_angles:
            q43 = posture(z, closed_close); q50 = q50_of(q43)
            tilt_ang.append(q43[order]); tilt_ff.append(B.static_ff(m, q50, order, B._part_w(planner, q50)))
        segs.append((REL_TILT, (len(tilt_seg_angles) - 1) * CHECK_DT, np.array(tilt_ang), np.array(tilt_ff)))
    segs.append((REL_OPEN, RP.OPEN_S, np.array(open_ang), np.array(open_ff)))
    if lift_rows.shape[0]:
        lift_seg = np.vstack([T_last[None, :], lift_rows])
        lift_ang, lift_ff = [], []
        for z in lift_seg:
            q43 = posture(z, closed_open); q50 = q50_of(q43)
            lift_ang.append(q43[order]); lift_ff.append(B.static_ff(m, q50, order, None))
        segs.append((REL_LIFT, (len(lift_seg) - 1) * CHECK_DT, np.array(lift_ang), np.array(lift_ff)))
    if len(Zw) >= 2:
        segs.append((REL_WITHDRAW, (len(Zw) - 1) * CHECK_DT, np.array(wd_ang), np.array(wd_ff)))
    last_a, last_f = (wd_ang[-1], wd_ff[-1]) if len(Zw) >= 2 else (open_ang[-1], open_ff[-1])   # open_ff[-1]: part weight ramped to zero
    segs.append((REL_STAND, RP.END_STAND_S, np.vstack([last_a] * 2), np.vstack([last_f] * 2)))
    v_max, a_max = _limits(Zw) if len(Zw) >= 3 else (0.0, 0.0)
    info = dict(open_frac=(None if RELEASE_FINGER_OPEN == 'per-finger' else RP.OPEN_FRAC), release_order=RELEASE_ORDER, fingers=names, closed_fingers=[round(float(v), 4) for v in close],
                open_target_fingers=[round(float(v), 4) for v in target], open_rows=RP.OPEN_ROWS, open_s=RP.OPEN_S,
                table_rows=len(Z), cut_row=k_cut, cut_table_s=round(k_cut * CHECK_DT, 4), front_x_at_table_end_m=round(float(fx[-1]), 4),
                front_x_at_cut_m=round(float(fx[k_cut]), 4), withdraw_rows=len(Zw), withdraw_s=round((len(Zw) - 1) * CHECK_DT, 4),
                withdraw_speed_max=round(v_max, 4), withdraw_accel_max=round(a_max, 4), withdraw_limits=dict(vmax=RP.WITHDRAW_VMAX, amax=RP.WITHDRAW_AMAX),
                withdraw_T_route=winfo.get('T_route'), withdraw_into_lead_in_s=None if t_join is None else round(max(0.0, float(t_join) - k_cut * CHECK_DT), 4),
                joint_names_checked=joint_names is not None, end_s=RP.END_STAND_S,
                hand_part_released_min_mm=round(hp_min, 3), hand_part_released_row=hp_row,
                finger_open=RELEASE_FINGER_OPEN, open_margin_rad=RP.JOINT_MARGIN_RAD, index_margin_relaxed=(RELEASE_FINGER_OPEN == 'per-finger'),
                tilt_deg=RELEASE_TILT_DEG, lift_m=RELEASE_LIFT_M,
                tilt=(None if not tilt_rows.shape[0] else tilt_info), lift=(None if not lift_rows.shape[0] else lift_info),
                offset_hold=hold_info)
    return dict(segs=segs, Zw=Zw, info=info, tilt_rows=tilt_rows, lift_rows=lift_rows, z_open=T_last)


def release_command_table(cand_Z, settle_s, rel_pre, cand_Zw):
    """Commanded arm rows (5 ms) of the release: table, settle (arm held at the table end), tilt rows, opening (held at the
    tilt end), lift rows, withdrawal (from its second row), stand. The opening holds once: no duplicate hold."""
    cand_Z = np.asarray(cand_Z, float)
    n_settle = int(round(settle_s / CHECK_DT))
    n_open = int(round(RP.OPEN_S / CHECK_DT))
    n_stand = int(round(RP.END_STAND_S / CHECK_DT))
    z_open = np.asarray(rel_pre['z_open'], float)
    return np.concatenate([cand_Z, np.repeat(cand_Z[-1:], n_settle, 0), np.asarray(rel_pre['tilt'], float).reshape(-1, 8),
                           np.repeat(z_open[None, :], n_open, 0), np.asarray(rel_pre['lift'], float).reshape(-1, 8),
                           np.asarray(cand_Zw, float)[1:], np.repeat(np.asarray(cand_Zw, float)[-1:], n_stand, 0)])


def _lowest_point(planner, T_part):
    """Lowest vertex (world) of the part pieces with the part at pose T_part (kinematic placement, no physics)."""
    import mujoco as mj
    d = planner.arm.d
    mj.mj_kinematics(planner.m, d)
    planner._place_pieces(d, (np.asarray(T_part[:3, 3], float).copy(), np.asarray(T_part[:3, :3], float).copy()))
    pts = []
    for g in planner.piece_geoms:
        mesh = planner.m.geom_dataid[g]
        if mesh < 0:
            continue
        v0, nv = planner.m.mesh_vertadr[mesh], planner.m.mesh_vertnum[mesh]
        R_ = np.asarray(d.geom_xmat[g], float).reshape(3, 3)
        pts.append(planner.m.mesh_vert[v0:v0 + nv] @ R_.T + d.geom_xpos[g])
    P_ = np.vstack(pts)
    return P_[int(np.argmin(P_[:, 2]))]


def _pose_z(planner, q50, T_part_target):
    """Arm and waist (8-vector, table layout) whose part pose is T_part_target, by planner IK from q50.
    Returns (z, info, q50_solution); the solution is the seed for the next step."""
    T_wp = np.asarray(planner.T_wp, float)
    Rw = T_part_target[:3, :3] @ T_wp[:3, :3].T
    pw = T_part_target[:3, 3] - Rw @ T_wp[:3, 3]
    q_new = planner._solve_near(np.asarray(q50, float).copy(), pw, Rw)
    err_mm = 1e3 * float(np.linalg.norm(planner._part_pose(q_new)[:3, 3] - T_part_target[:3, 3]))
    if err_mm > 0.5:
        raise ValueError('release IK: part pose not reached (%.2f mm)' % err_mm)
    z = np.concatenate([np.asarray(q_new[36:43], float), [float(q_new[19])]])
    return z, dict(ik_err_mm=round(err_mm, 4)), np.asarray(q_new, float)


TILT_STEP_DEG = 0.5                # the tilt is solved in steps of this size, each seeded from the previous solution
TILT_MIN_MM = 2.0                  # signed part-to-rack clearance required at every tilt step
ACC_MAX_RAD_S2 = 2.0               # joint acceleration limit of the release rows (tilt, lift); refused above it
TILT_DURATIONS_S = (1.0, 1.5, 2.0, 3.0, 4.0)   # tried in order; the first whose rows meet ACC_MAX_RAD_S2 is used
LIFT_DURATIONS_S = (0.3, 0.6, 1.0, 1.5)
HOLD_CLEAR_MM = 5.0                # the offset is held until the hand is this far (signed) from the released part
HOLD_MIN_MM = 1.0                  # the blended withdrawal must keep the hand at least this far from the released part


def row_accel_max(rows):
    """Largest joint acceleration (rad/s^2, second difference on the 5 ms grid) of arm and waist rows."""
    R = np.asarray(rows, float).reshape(-1, 8)
    if R.shape[0] < 3:
        return 0.0
    return float(np.max(np.abs(np.diff(R, 2, axis=0))) / CHECK_DT ** 2)


def _hand_part_mm(planner, q50, T_rel):
    """Signed hand-to-part distance (mm), part fixed at T_rel, hand at posture q50 (kinematics only)."""
    import mujoco as mj
    from trimstack.insert_plan import PART_QUERY_M
    planner.arm.d.qpos[:50] = q50
    mj.mj_kinematics(planner.m, planner.arm.d)
    return 1e3 * float(planner._pieces_dist(planner.arm.d, planner.hand_geoms, PART_QUERY_M, (T_rel[:3, 3].copy(), T_rel[:3, :3].copy()))[0])


def _tilt_z(planner, q50, T_part, tilt_deg):
    """Tilt the part by tilt_deg about the rest-lean axis through its lowest point (the lower edge). The wrist is solved in
    TILT_STEP_DEG steps, each seeded from the last (no jump to another branch); the rows are the smoothstep profile through
    those steps. Returns (rows (n, 8) of arm and waist, info). Raises if the part is closer than TILT_MIN_MM to the rack."""
    from scipy.spatial.transform import Rotation as Rot
    piv = _lowest_point(planner, T_part)
    axis = RP.REST_LEAN_AXIS / np.linalg.norm(RP.REST_LEAN_AXIS)
    K = max(1, int(np.ceil(float(tilt_deg) / TILT_STEP_DEG)))
    steps, seed, ik_err = [], np.asarray(q50, float).copy(), 0.0
    for k in range(1, K + 1):
        Rt = Rot.from_rotvec(np.radians(float(tilt_deg) * k / K) * axis).as_matrix()
        T_t = np.eye(4)
        T_t[:3, :3] = Rt @ T_part[:3, :3]
        T_t[:3, 3] = piv + Rt @ (T_part[:3, 3] - piv)
        z, inf_k, seed = _pose_z(planner, seed, T_t)
        ik_err = max(ik_err, inf_k['ik_err_mm'])
        steps.append((z, seed.copy(), T_t))
    clear = []
    for z, q_s, T_t in steps:
        clear.append(1e3 * float(planner._clearance_in_hand(q_s)[0]))
    if min(clear) < TILT_MIN_MM:
        raise ValueError('release tilt %.1f deg: part-to-rack %.2f mm at the worst step (need %.1f)' % (tilt_deg, min(clear), TILT_MIN_MM))
    Z0 = np.asarray(q50, float)
    Zs = np.vstack([np.concatenate([Z0[36:43], [Z0[19]]])] + [z for z, _, _ in steps])
    for dur in TILT_DURATIONS_S:
        n = int(round(dur / CHECK_DT))
        u = RP.smoothstep(np.arange(1, n + 1) / float(n)) * K
        rows = np.vstack([np.array([np.interp(x, np.arange(K + 1), Zs[:, c]) for c in range(8)]) for x in u])
        if row_accel_max(np.vstack([Zs[0][None, :], rows])) <= ACC_MAX_RAD_S2:
            info = dict(tilt_deg=float(tilt_deg), steps=K, ik_err_mm=round(ik_err, 4), min_part_rack_mm=round(min(clear), 3),
                        pivot=[round(float(v), 5) for v in piv])
            return rows, info
    raise ValueError('release tilt %.1f deg: joint acceleration above %.1f rad/s^2 for every duration up to %.1f s'
                     % (tilt_deg, ACC_MAX_RAD_S2, TILT_DURATIONS_S[-1]))


def _release_settle(bench, legs, cand_mon, hold_angles, hold_ff, thr, times, poses):
    """Settle at the last commanded row (arm and fingers held) until the quiet condition holds for QUIET_HOLD_S, or
    SETTLE_MAX_S elapses. Uses the policy-side IMU attitude (legs.imu) and the leg encoders only. Samples every 10 ms."""
    det = RP.QuietDetector(thr['thr_pelvis_rad_s'], thr['thr_leg_rad_s'])
    t0 = float(bench.d.time)
    det.update(t0, legs.imu, bench.d.qpos[7:19])
    status = 'moving'
    while status == 'moving':
        t_before = float(bench.d.time)
        bench.run('settle', RP.SETTLE_STEP_S, np.repeat(np.asarray(hold_angles, float)[None], 2, 0),
                  np.repeat(np.asarray(hold_ff, float)[None], 2, 0), times, poses)
        if cand_mon is not None and cand_mon.stop is not None:
            status = 'contact'                  # a monitor stop ends the chunk early: report it, not as a time error
            break
        if float(bench.d.time) < t_before + RP.SETTLE_STEP_S - 1e-9:
            raise RuntimeError('settle chunk did not advance the simulated time (%.4f -> %.4f)' % (t_before, float(bench.d.time)))
        status = det.update(float(bench.d.time), legs.imu, bench.d.qpos[7:19])
    return dict(case=status, t_start=round(t0, 4), t_end=round(float(bench.d.time), 4), settle_s=round(float(bench.d.time) - t0, 4),
                last_sample=det.last, thresholds=dict(pelvis_rad_s=thr['thr_pelvis_rad_s'], leg_rad_s=thr['thr_leg_rad_s']))


LEFT_ARM_ROOT = 'left_shoulder'


def _left_arm_bodies(m):
    out = set()
    for b in range(m.nbody):
        c = b
        while c > 0:
            if (m.body(c).name or '').startswith(LEFT_ARM_ROOT):
                out.add(b)
                break
            c = int(m.body_parentid[c])
    return out


def release_evaluation(bench, planner, rows, marks, t_end, dest, slots, robot_touching, warnings):
    """Evaluator only: simulator truth. Never fed back to the control. Phases from the run marks: settle [table end, open
    start), open [open start, withdraw start), withdraw [withdraw start, stand start), stand [stand start, end)."""
    import mujoco as mj
    from trimstack.insert_bench import RACK_BODIES
    from trimstack.place_eval import score
    m = bench.m
    T = np.asarray(rows[:, 0], float)
    mk = dict(marks)
    need = (REL_SETTLE, REL_OPEN, REL_WITHDRAW, REL_STAND)
    if any(k not in mk for k in need):
        return dict(error='release marks missing: %s' % sorted(set(need) - set(mk)))
    bounds = dict(settle=(mk[REL_SETTLE], mk[REL_OPEN]), open=(mk[REL_OPEN], mk[REL_WITHDRAW]),
                  withdraw=(mk[REL_WITHDRAW], mk[REL_STAND]), stand=(mk[REL_STAND], t_end))
    def row_at(t):
        return int(min(np.searchsorted(T, t + 1e-9), len(T) - 1))
    def part_at(t):
        return np.asarray(rows[row_at(t), 146:153], float)
    rb = m.body('target_cart').id
    pr = np.asarray(bench.d.xpos[rb], float)
    Rr = np.asarray(bench.d.xmat[rb], float).reshape(3, 3)
    def in_rack(pose):
        return dict(xyz_mm=[round(float(v) * 1e3, 2) for v in Rr.T @ (pose[:3] - pr)])
    pts = dict(table_end=part_at(mk[REL_SETTLE]), after_settle=part_at(mk[REL_OPEN]), after_open=part_at(mk[REL_WITHDRAW]),
               end=part_at(t_end))
    out = dict(part_in_rack_frame={k: in_rack(v) for k, v in pts.items()},
               displacement_by_opening_mm=round(1e3 * float(np.linalg.norm(pts['after_open'][:3] - pts['after_settle'][:3])), 2),
               displacement_by_withdrawal_mm=round(1e3 * float(np.linalg.norm(pts['end'][:3] - pts['after_open'][:3])), 2),
               rack_frame_body='target_cart', rack_frame_note='rack pose read at the run end (the rack is fixed)')
    pid = m.body(RUN_PART_BODY).id
    rests = set()
    for c in bench.d.contact:
        if c.dist > 0:
            continue
        b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
        if pid in (b1, b2):
            other = b2 if b1 == pid else b1
            if other != pid:
                rests.add(m.body(other).name)
    out['part_rests_on_bodies'] = sorted(rests)
    def cm(g):
        return int(m.geom_contype[g]) != 0 or int(m.geom_conaffinity[g]) != 0
    def collides(g1, g2):
        return bool((m.geom_contype[g1] & m.geom_conaffinity[g2]) or (m.geom_contype[g2] & m.geom_conaffinity[g1]))
    hand_set = set(int(g) for g in planner.hand_geoms)
    part_g = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) == pid and cm(g)]
    hand_g = [g for g in sorted(hand_set) if cm(g)]
    rack_g = [g for g in range(m.ngeom) if m.body(int(m.geom_bodyid[g])).name in RACK_BODIES and cm(g)]
    def _arm_body(name):
        return name.startswith('right_') and any(k in name for k in ('shoulder', 'elbow', 'wrist')) and not name.startswith('right_hand')
    arm_g = [g for g in range(m.ngeom) if _arm_body(m.body(int(m.geom_bodyid[g])).name or '') and g not in hand_set and cm(g)]
    left_b = _left_arm_bodies(m)
    dd = mj.MjData(m)
    CAP = 0.05
    stats = {}
    for name, (ta, tb) in bounds.items():
        i0, i1 = row_at(ta), row_at(tb)
        hp, ar, hr, left_n, left_names, n = CAP, CAP, CAP, 0, set(), 0
        base_pelvis = np.asarray(rows[i0, 2:4], float)
        ankles0 = np.asarray(rows[i0, 155:161], float)
        foot_max, yaw0 = 0.0, float(rows[i0, 9])
        pelvis_dxy, pelvis_dyaw = 0.0, 0.0
        for i in range(i0, i1 + 1, 10):
            r = rows[i]
            dd.qpos[:] = bench.d.qpos
            dd.qpos[0:7] = r[2:9]
            dd.qpos[7:50] = r[10:53]
            dd.qpos[bench.part_adr:bench.part_adr + 7] = r[146:153]
            mj.mj_forward(m, dd)
            n += 1
            for g1 in hand_g:
                for g2 in part_g:
                    if collides(g1, g2):
                        hp = min(hp, float(mj.mj_geomDistance(m, dd, g1, g2, CAP, np.zeros(6))))
            for g1 in hand_g:
                for g2 in rack_g:
                    if collides(g1, g2):
                        hr = min(hr, float(mj.mj_geomDistance(m, dd, g1, g2, CAP, np.zeros(6))))
            for g1 in arm_g:
                for g2 in rack_g:
                    if collides(g1, g2):
                        ar = min(ar, float(mj.mj_geomDistance(m, dd, g1, g2, CAP, np.zeros(6))))
            for k in range(dd.ncon):
                c = dd.contact[k]
                if c.dist > 0:
                    continue
                b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
                in1, in2 = b1 in left_b, b2 in left_b
                if in1 != in2:
                    left_n += 1
                    left_names.add(m.body(b1 if in1 else b2).name + ' <-> ' + m.body(b2 if in1 else b1).name)
            pelvis_dxy = max(pelvis_dxy, float(np.linalg.norm(np.asarray(r[2:4]) - base_pelvis)))
            pelvis_dyaw = max(pelvis_dyaw, abs(float(r[9]) - yaw0))
            foot_max = max(foot_max, float(np.max(np.abs(np.asarray(r[155:161]) - ankles0))))
        stats[name] = dict(t=[round(float(ta), 3), round(float(tb), 3)], samples=n, hand_part_min_mm=round(1e3 * hp, 2),
                           arm_rack_min_mm=round(1e3 * ar, 2), hand_rack_min_mm=round(1e3 * hr, 2), distance_cap_mm=round(1e3 * CAP, 1),
                           left_arm_contacts=left_n, left_arm_contact_pairs=sorted(left_names),
                           pelvis_max_dxy_mm=round(1e3 * pelvis_dxy, 2), pelvis_max_dyaw_deg=round(float(np.degrees(pelvis_dyaw)), 3),
                           foot_max_move_mm=round(1e3 * foot_max, 2))
    out['phases'] = stats
    i_o = row_at(mk[REL_OPEN])
    if (t_end - mk[REL_OPEN]) < 0.5 - 1e-9:
        out['placement'] = dict(error='pose history shorter than 0.5 s')
    else:
        out['placement'] = score(bench.verts, T[i_o:], np.asarray(rows[i_o:, 146:153], float), dest, list(slots.values()),
                                 robot_touching=robot_touching, warnings=warnings)
    return out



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
