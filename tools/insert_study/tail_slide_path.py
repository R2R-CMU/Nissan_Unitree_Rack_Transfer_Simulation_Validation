"""Tail slide path, kinematic check (no physics), part1 at D01: from the -90 mm tail-down rest to the -20 mm trailing end.

Held by a tail pinch candidate from tail_pinch_check.py (its rows carry T_wrist_part, open, close). The part keeps the
rest orientation (roll 90, no pivot). Each step moves the trailing end toward -20 mm along world +x and, where the part
would touch the rack, raises the origin by the smallest vertical lift (0.5 mm steps) that gives part-rack clearance
>= the contact tolerance. That lift is reported; the path is a kinematic envelope, not a dynamics solution.

Per step: arm IK from the previous posture (joint jump <= 0.28 rad), part-rack clearance (planner geometry), hand-rack
clearance with the grasp closed and with the fingers open (both >= 5 mm; distances are capped at 50 mm in the planner),
and the binding pair when a hand clearance is below 5 mm. The path stops at the first failing step.

Sampling: 81 samples (about 1 mm of trailing-end travel each). Between samples the path is NOT checked; the
result is a sampled envelope, not a continuous-path certificate.
Usage: python -B tools/insert_study/tail_slide_path.py PINCH.json OUT.json [--candidate ID] [--steps N]
  OUT.json must not exist. Needs TRIM_ROOT, TRIM_MODELS, MUJOCO_GL=egl."""
import argparse, json, sys
from scipy.spatial.transform import Rotation as Rot
from pathlib import Path
import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tail_pinch_check as TP
from trimstack.motion import Unreachable
from trimstack.insert_plan import PART_QUERY_M, PUSH_QUERY_M
from trimstack.grasp_pinch import NAMES

SUPPORT_GEOM = None   # set in main() from the model: D_shelf1
PART_TOL_MM = -0.05   # part-rack gate: the physics rest sits in contact at -0.01 mm; anything below -0.05 mm is penetration
HAND_MIN_MM = 5.0
JUMP_MAX = 0.28
LIFT_STEP_M = 0.0005
LIFT_MAX_M = 0.15
X_END_MM = -20.0


def part_rack_mm(P, p, R):
    return 1e3 * float(P._pieces_dist(P.arm.d, P.rack_geoms, PART_QUERY_M, (p, R))[0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pinch', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--candidate', default=None)
    ap.add_argument('--steps', type=int, default=81)
    ap.add_argument('--pivot', action='store_true',
                    help='lip-supported pivot: orientation slerped and y lerped from the -90 rest to the -20 rest, trailing end '
                         'prescribed, origin z the lowest value with part-rack >= tolerance (part on the lip)')
    ap.add_argument('--hover-mm', type=float, default=None,
                    help='with --pivot: hold the part this far above its lip-supported contact height (the same solver, for the commanded roll); '
                         'the part-rack gate still applies')
    ap.add_argument('--roll-end-deg', type=float, default=None,
                    help='with --hover-mm: commanded roll (XYZ intrinsic, deg) at the trailing end; roll is linear from the -90 rest')
    ap.add_argument('--clearance-mm', type=float, default=None,
                    help='with --pivot: require the part to stay at least this far (mm, planner distance) from every rack geom '
                         'except the support geom (D_shelf1, the lip shelf), at every step; default off')
    ap.add_argument('--resolve-clearance', type=float, default=None,
                    help='with --pivot: re-solve the free variables (y offset, trailing-end offset per step) so that every rack geom '
                         'except the support shelf stays at least this far (mm) from the part; the requirement tapers linearly from '
                         'the step-0 rest clearance to this value at 15%% of the path and back to 0 at the end')
    ap.add_argument('--resolve-grid-mm', type=float, default=1.5, help='with --resolve-clearance: grid step of the offsets')
    ap.add_argument('--resolve-range-mm', type=float, default=6.0, help='with --resolve-clearance: offset range (+-)')
    ap.add_argument('--pivot-roll-end-deg', type=float, default=0.0,
                    help='with --pivot: rotate the end orientation (-20 rest) about world x by this many degrees before the slerp (0 = unchanged; recorded only when nonzero)')
    ap.add_argument('--roll-ramp-t', type=float, default=1.0,
                    help='with --hover-mm: fraction of the slide over which the commanded roll reaches --roll-end-deg, then holds')
    a = ap.parse_args()
    if a.clearance_mm is not None and not a.pivot:
        ap.error('--clearance-mm needs --pivot')
    if a.resolve_clearance is not None and not a.pivot:
        ap.error('--resolve-clearance needs --pivot')
    if a.pivot_roll_end_deg != 0.0 and not a.pivot:
        ap.error('--pivot-roll-end-deg needs --pivot')
    if a.pivot_roll_end_deg != 0.0 and a.hover_mm is not None:
        ap.error('--pivot-roll-end-deg is not applied in --hover-mm mode')
    if a.resolve_grid_mm <= 0:
        ap.error('--resolve-grid-mm must be positive')
    if a.hover_mm is None:
        assert a.roll_end_deg is None and a.roll_ramp_t == 1.0, '--roll-end-deg and --roll-ramp-t need --hover-mm'
    if a.out.exists():
        sys.exit('choose a new output file')
    pinch = json.loads(a.pinch.read_text())
    rows = [r for r in pinch['candidates'] if r.get('ik_ok') and 'T_wrist_part' in r]
    if a.candidate:
        rows = [r for r in rows if r['id'] == a.candidate]
    if not rows:
        sys.exit('no candidate with IK at the rest pose')

    P, q0 = TP.planner_setup()
    global SUPPORT_GEOM
    SUPPORT_GEOM = P.m.geom('target_row1_shelf').id       # the lip support (sim D_shelf1)
    verts = np.asarray(P.hull_V, float)
    rest = TP.rest_pose(-90.0)
    p0 = rest[:3].copy()                      # world frame
    R0 = np.empty(9)
    mj.mju_quat2Mat(R0, rest[3:7])
    R0 = R0.reshape(3, 3)
    X0 = 1e3 * float((verts @ R0.T + p0)[:, 0].min())
    dx = (X_END_MM - X0) * 1e-3
    print(json.dumps(dict(trailing_end_rest_mm=round(X0, 2), dx_mm=round(1e3 * dx, 2))), flush=True)

    R_end, p_end = None, None
    if a.pivot:
        from scipy.spatial.transform import Rotation as Rot, Slerp
        rest_end = TP.rest_pose(-20.0)
        p_end = rest_end[:3].copy()
        R_end = np.empty(9); mj.mju_quat2Mat(R_end, rest_end[3:7]); R_end = R_end.reshape(3, 3)
        if a.pivot_roll_end_deg != 0.0:
            from scipy.spatial.transform import Rotation as _Rot
            R_end = (_Rot.from_euler('x', a.pivot_roll_end_deg, degrees=True) * _Rot.from_matrix(R_end)).as_matrix()
        slerp = Slerp([0.0, 1.0], Rot.from_matrix(np.stack([R0, R_end])))
    if a.hover_mm is not None:
        assert a.pivot and a.roll_end_deg is not None, '--hover-mm needs --pivot and --roll-end-deg'
        assert 0.0 < a.roll_ramp_t <= 1.0, '--roll-ramp-t must be in (0, 1]'
        rpy0 = Rot.from_matrix(R0).as_euler('XYZ', degrees=True)
        rpy_end = Rot.from_matrix(R_end).as_euler('XYZ', degrees=True)

    def pose_at(t, dy=0.0, dxt=0.0):
        if not a.pivot:
            return p0 + np.array([t * dx, 0.0, 0.0]), R0, None
        hover = 0.0
        if a.hover_mm is not None:
            # commanded orientation: pitch/yaw lerp from the -90 rest to the -20 rest, roll lerp to --roll-end-deg
            rpy = (1 - t) * rpy0 + t * rpy_end
            rpy[0] = rpy0[0] + (a.roll_end_deg - rpy0[0]) * min(1.0, t / a.roll_ramp_t)
            R = Rot.from_euler('XYZ', rpy, degrees=True).as_matrix()
            hover = a.hover_mm * 1e-3
        else:
            R = slerp(float(t)).as_matrix()
        x_target = X0 * 1e-3 + t * dx + dxt    # trailing end (min x) prescribed (plus the re-solve offset)
        x_o = x_target - float((verts @ R.T)[:, 0].min())
        y_o = (1 - t) * p0[1] + t * p_end[1] + dy
        pc = lambda z: part_rack_mm(P, np.array([x_o, y_o, z]), R)
        # support z: start from the interpolated rest height (in contact at both ends), move up if that is not clear,
        # then descend in 1 mm steps until the part first penetrates (part-rack < tolerance) and bisect. The part rests
        # on the lowest feasible z of its band. (The planner query caps at 50 mm, so a scan from far below reads clear.)
        z_start = (1 - t) * p0[2] + t * p_end[2]
        z_ok = z_start
        n_up = 0
        while pc(z_ok) < PART_TOL_MM and n_up < 200:
            z_ok += 0.001
            n_up += 1
        z_bad = z_ok - 0.001
        while pc(z_bad) >= PART_TOL_MM and z_bad > z_start - 0.3:
            z_ok = z_bad
            z_bad -= 0.001
        for _ in range(12):
            mid = 0.5 * (z_ok + z_bad)
            if pc(mid) >= PART_TOL_MM:
                z_ok = mid
            else:
                z_bad = mid
        return np.array([x_o, y_o, z_ok + hover]), R, z_ok

    def other_clear(p_, R_):
        others = [g for g in P.rack_geoms if g != SUPPORT_GEOM]
        dd, _, _, gg = P._pieces_dist(P.arm.d, others, PUSH_QUERY_M, (p_, R_))
        name = (P.m.geom(gg).name or P.m.body(P.m.geom_bodyid[gg]).name) if gg >= 0 else None
        return 1e3 * float(dd), name

    def req_mm(t, r0):
        M, TP_ = a.resolve_clearance, 0.15
        if t < TP_:
            return r0 + (M - r0) * t / TP_
        if t > 1 - TP_:
            return M * (1 - t) / TP_
        return M

    def resolve_pose(t, r0):
        """Free-variable search at step t: first offset (nearest to nominal) whose non-support clearance meets the taper.
        Returns (p, R, info); info['feasible'] False means no candidate met it (best achievable reported)."""
        req = req_mm(t, r0)
        g = a.resolve_grid_mm * 1e-3
        n = int(round(a.resolve_range_mm / a.resolve_grid_mm))
        vals = [i * g for i in range(-n, n + 1)]
        cands = sorted([(abs(u) + abs(v), u, v) for u in vals for v in vals])
        best = None
        for _, dy, dxt in cands:
            p_, R_, _ = pose_at(t, dy, dxt)
            c, name = other_clear(p_, R_)
            if best is None or c > best['clear_mm']:
                best = dict(clear_mm=round(c, 2), body=name, dy_mm=round(1e3 * dy, 2), dxt_mm=round(1e3 * dxt, 2), p=p_, R=R_)
            if c >= req:
                return p_, R_, dict(feasible=True, req_mm=round(req, 2), clear_mm=round(c, 2), body=name,
                                    dy_mm=round(1e3 * dy, 2), dxt_mm=round(1e3 * dxt, 2))
        return best['p'], best['R'], dict(feasible=False, req_mm=round(req, 2), clear_mm=best['clear_mm'], body=best['body'],
                                          dy_mm=best['dy_mm'], dxt_mm=best['dxt_mm'])

    out = []
    for row in rows:
        P.set_in_hand(np.asarray(row['T_wrist_part'], float))
        close = P.arm.fingers_q(row['close'])
        opened = P.arm.fingers_q(row['open'])
        q = q0.copy()
        rec = dict(id=row['id'], steps=[], stopped_at=None)
        for k, t in enumerate(np.linspace(0.0, 1.0, a.steps)):
            # smallest lift with part-rack >= tolerance (the rest contact at t = 0 needs none)
            if a.pivot and a.resolve_clearance is not None:
                if k == 0:
                    r0_mm = other_clear(*pose_at(0.0)[:2])[0]
                p, Rk, rinfo = resolve_pose(float(t), r0_mm)
                lift = float(p[2] - p0[2])
            elif a.pivot:
                p, Rk, _ = pose_at(t)
                lift = float(p[2] - p0[2])
            else:
                lift = 0.0
                while part_rack_mm(P, p0 + np.array([t * dx, 0.0, lift]), R0) < PART_TOL_MM:
                    lift += LIFT_STEP_M
                    if lift > LIFT_MAX_M:
                        break
                p = p0 + np.array([t * dx, 0.0, lift])
                Rk = R0
            step = dict(resolve=(rinfo if a.pivot and a.resolve_clearance is not None else None))
            step.update(t=round(float(t), 3), trailing_end_mm=round(1e3 * float((verts @ Rk.T + p)[:, 0].min()), 2),
                        lift_mm=round(1e3 * lift, 2), origin_mm=[round(1e3 * float(c), 2) for c in p])
            if abs(lift) > LIFT_MAX_M:
                why = 'no lift up to %.0f mm' % (1e3 * LIFT_MAX_M) if lift > 0 else 'no support within %.0f mm below' % (1e3 * LIFT_MAX_M)
                step.update(ok=False, fails=['part-rack: ' + why])
                rec['steps'].append(step); rec['stopped_at'] = k; break
            try:
                qs = q.copy(); qs[-7:] = close
                q_new = P._solve_near(qs, *P._wrist_for_part(Rk, p))
            except Unreachable as exc:
                step.update(ok=False, fails=['wrist IK: %s' % str(exc)[:80]])
                rec['steps'].append(step); rec['stopped_at'] = k; break
            jump = float(np.abs(q_new[36:43] - q[36:43]).max())
            q = q_new
            qc = q.copy(); qc[-7:] = close
            qo = q.copy(); qo[-7:] = opened
            det = P.part_rack_detail(qc, (p, Rk))
            part = float(det['dist_mm'])
            step['part_rack_geom'] = det['geom']
            hc = 1e3 * float(P._hand_rack(qc))
            ho = 1e3 * float(P._hand_rack(qo))
            step.update(part_rack_mm=round(part, 2), hand_rack_closed_mm=round(hc, 2), hand_rack_open_mm=round(ho, 2),
                        jump_rad=round(jump, 3))
            if hc < HAND_MIN_MM:
                step['binding_closed'] = TP.binding(P, qc)
            if ho < HAND_MIN_MM:
                step['binding_open'] = TP.binding(P, qo)
            fails = []
            # step 0 is the first solve from the insertion-end seed (not a path step): its jump is reported, not gated
            if k > 0 and jump > JUMP_MAX:
                fails.append('joint jump')
            if part < PART_TOL_MM:
                fails.append('part-rack: penetration %.2f mm' % part)
            if a.pivot and a.resolve_clearance is not None and not rinfo['feasible']:
                fails.append('resolve: best non-support clearance %.2f mm to %s, need %.2f' % (rinfo['clear_mm'], rinfo['body'], rinfo['req_mm']))
            if a.clearance_mm is not None:
                # clearance from every rack geom except the support shelf (sim D_shelf1; planner target_row1_shelf)
                others = [g for g in P.rack_geoms if g != SUPPORT_GEOM]
                P.arm.d.qpos[:] = qc
                mj.mj_kinematics(P.m, P.arm.d)
                dc, _, _, gc = P._pieces_dist(P.arm.d, others, PUSH_QUERY_M, (p, Rk))
                step['clearance_mm'] = round(1e3 * float(dc), 2)
                step['clearance_geom'] = ((P.m.geom(gc).name or P.m.body(P.m.geom_bodyid[gc]).name) if gc >= 0 else None)
                if 1e3 * float(dc) < a.clearance_mm:
                    fails.append('clearance: %.2f mm to %s (need %.1f)' % (1e3 * float(dc), step['clearance_geom'], a.clearance_mm))
            if hc < HAND_MIN_MM:
                fails.append('hand-rack closed')
            if ho < HAND_MIN_MM:
                fails.append('hand-rack open')
            step.update(ok=not fails, fails=fails)
            rec['steps'].append(step)
            print(row['id'], json.dumps(step), flush=True)
            if fails:
                rec['stopped_at'] = k
                break
        rec['path_complete'] = rec['stopped_at'] is None
        ok = [s for s in rec['steps'] if 'part_rack_mm' in s]
        if ok:
            rec['min_part_rack_mm'] = min(s['part_rack_mm'] for s in ok)
            rec['min_hand_rack_closed_mm'] = min(s['hand_rack_closed_mm'] for s in ok)
            rec['min_hand_rack_open_mm'] = min(s['hand_rack_open_mm'] for s in ok)
            passed = [s_['lift_mm'] for s_ in rec['steps'] if s_.get('ok')]
            rec['lift_mm_passing_min_max'] = [min(passed), max(passed)] if passed else None
        rec['reached_trailing_end_mm'] = rec['steps'][-1]['trailing_end_mm'] if rec['steps'] else None
        out.append(rec)
        print(row['id'], 'complete' if rec['path_complete'] else 'stopped at step %s' % rec['stopped_at'], flush=True)

    val = None
    if a.pivot and a.hover_mm is None:
        pz = pose_at(1.0)[0]
        val = dict(solved_origin_t1_mm=[round(1e3 * float(c), 2) for c in pz],
                   sim_rest_m20_origin_mm=[round(1e3 * float(c), 2) for c in p_end],
                   origin_difference_mm=[round(1e3 * float(c), 2) for c in (pz - p_end)])
        print(json.dumps(dict(pivot_validation=val)), flush=True)
    mode = 'lip-supported pivot (slerp orientation, prescribed trailing end, z on the lip)' if a.pivot else 'fixed rest orientation, lift only where needed'
    if a.hover_mm is not None:
        mode = ('hover pivot (roll lerp to %.1f deg reached at fraction %.2f, pitch/yaw lerp to the -20 rest, origin %.1f mm above the lip-support height)'
                % (a.roll_end_deg, a.roll_ramp_t, a.hover_mm))
    doc = dict(pivot_validation=val, scope='tail slide path, part1 at D01, ' + mode + '; kinematic, sampled, planner IK and clearance, no physics',
               gates=dict(part_rack_mm_min=PART_TOL_MM, hand_rack_mm_min=HAND_MIN_MM, joint_jump_rad_max=JUMP_MAX,
                          samples=a.steps, lift_max_mm=LIFT_MAX_M * 1e3,
                          clearance_mm_min=a.clearance_mm, clearance_excluded_geom='target_row1_shelf' if a.clearance_mm is not None else None,
                          resolve_clearance_mm=a.resolve_clearance, resolve_grid_mm=a.resolve_grid_mm, resolve_range_mm=a.resolve_range_mm),
               trailing_end_rest_mm=round(X0, 2), trailing_end_target_mm=X_END_MM, candidates=out,
               hover_mm=a.hover_mm, roll_end_deg=a.roll_end_deg, roll_ramp_t=a.roll_ramp_t)
    if a.pivot_roll_end_deg != 0.0:
        doc['pivot_roll_end_deg'] = a.pivot_roll_end_deg
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, 'x') as fh:
        json.dump(doc, fh, indent=1)
    print('wrote', a.out, flush=True)


if __name__ == '__main__':
    main()
