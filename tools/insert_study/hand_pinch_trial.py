"""Real-hand tail pinch trial on the Bench (released Dex3 MJCF, force-limited six-axis fixture, gravity, contacts).

Scene: destination rack D01 (all contact geoms; Bench spec rack_index 1, rack_full) with part1 free at the -90 tail-down
rest (release_map / pinch JSON). Hand: Bench hand, real finger actuators (joint force limits as the Bench defines them),
real fingertip friction. Fixture: Bench six-axis wrist (90 N / 5 N m).

Common phases: approach (fingers open) from the pre-grasp (candidate wrist minus 0.12 m along +x); close to the candidate
finger targets; follow the pivot path (fixture wrist = commanded part pose composed with the candidate's T_wrist_part).
These are commanded fixture targets, not sim part poses.

Variants (--variant):
  grasp_push            (default; the earlier design) release at the path end, retract, re-grasp at the measured part
                        pose (PERCEPTION STAND-IN), grasp push to +6 mm (fingers closed on the tab), open, retract, score.
  release_no_push       release at the path end (fingers open 1 s, hold, retract 0.12 m along -x, settle), score. No push.
  release_fingertip_push release at the path end as above, then an OPEN-fingertip push: the open digit pad nearest the
                        trailing-face centre (the sim part pose is read for this target: PERCEPTION STAND-IN) is placed
                        1.5 mm behind the trailing face and the hand moves +x until the trailing end is at +6 mm, then
                        retracts and settles; score.
  hold_rest_release     hold the fixture at the path-end wrist (the -20 rest pose composed with T_wrist_part) for --hold-s
                        with fingers closed, then release as release_no_push, score.

Orientation: at each logged point the part orientation relative to the release-map -20 rest (rest_end) is decomposed as
roll/pitch/yaw (xyz intrinsic, body frame of the rest) plus the total angle. These are evaluation metrics (sim truth).
place_eval is evaluator truth only (called after the hand is clear of the part).
--seed jitters the grasp wrist by up to 1 mm and 1 deg (approach-seed stand-in).

Usage: python -B tools/insert_study/hand_pinch_trial.py --pinch P.json --pivot V.json --candidate ID --variant NAME --out NEWDIR --label NAME [--seed N] [--hold-s 2.0]
"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot, Slerp

ap = argparse.ArgumentParser()
ap.add_argument('--pinch', type=Path, required=True)
ap.add_argument('--pivot', type=Path, required=True)
ap.add_argument('--candidate', required=True)
ap.add_argument('--variant', default='grasp_push',
                choices=['grasp_push', 'release_no_push', 'release_fingertip_push', 'hold_rest_release'])
ap.add_argument('--out', type=Path, required=True)
ap.add_argument('--label', required=True)
ap.add_argument('--seed', type=int, default=None)
ap.add_argument('--hold-s', type=float, default=2.0)
ap.add_argument('--release-json', type=Path, default=Path('/home/r2r/nissan-dec-wt-insert-plan/validation/insert_tail_study/release_map_rest_poses.json'))
ap.add_argument('--push-to-mm', type=float, default=6.0)
ap.add_argument('--push-speed-mm-s', type=float, default=10.0)
ap.add_argument('--step-s', type=float, default=0.1)
ap.add_argument('--allow-partial', action='store_true', help='follow the pivot path only up to its kinematic stop')
ap.add_argument('--cl-target', choices=['rest', 'init'], default='rest', help='closed-loop target: -20 leaning rest (rest) or release-map initial pose, upright nominal at slot-centre y (init)')
ap.add_argument('--closed-loop', type=int, default=0, help='path-end pose correction iterations (labelled pose stand-in)')
ap.add_argument('--close-order', choices=['sim', 'opp_first'], default='sim', help='sim: all digits close together (default, earlier design); opp_first: opposing digits first, thumb second (close_study order)')
ap.add_argument('--open-extra', type=float, default=0.0, help='open the digits this fraction of the close-open travel beyond the candidate open pose (close_study approach; joint limits respected). 0 = candidate open pose')
ap.add_argument('--grip-min-N', type=float, default=3.0, help='post-close grip assertion (enforced only with --close-order opp_first): thumb and the opposing digit must each reach this force, else the path is not run')
ap.add_argument('--plan-shift-mm', type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=('X', 'Y', 'Z'), help='add this bench-frame offset (mm) to every wrist path target; compensates the measured post-close part-in-hand offset (0 = unchanged)')
ap.add_argument('--abort-mm', type=float, default=20.0, help='evaluator abort threshold on part origin error from the commanded pose (default 20 mm, unchanged)')
ap.add_argument('--nudge-mm', type=float, default=0.0, help='after release: open-fingertip nudge toward -Y, this far')
ap.add_argument('--tipup-mm', type=float, default=0.0, help='development tip-up primitive after release: index pad on the upper edge of the leaning (-Y) side, pushed toward +Y in steps up to this total travel (0 = off)')
ap.add_argument('--tipup-step-mm', type=float, default=2.0, help='tip-up step (mm)')
ap.add_argument('--tipup-mode', choices=['side', 'top'], default='side', help='side: -Y side upper edge, push +Y (blocked by the cheek); top: index pad on the top edge near the -Y wall from above, press lightly, drag +Y')
ap.add_argument('--tipup-press-cap-N', type=float, default=5.0, help='top mode: press/drag normal cap (N)')
ap.add_argument('--lag-ff-json', type=Path, default=None, help='feedforward: command the hand orientation R_plan * Exp(-rel_k) using the per-step lag table (rel = part relative to plan, measured on a calibration seed)')
ap.add_argument('--tipup-cap-N', type=float, default=10.0, help='abort the tip-up push when the index pad normal force exceeds this')
ap.add_argument('--clean-retract', action='store_true', help='after opening: back the hand off the part along the planned pad-to-centre direction (--retreat-mm), then withdraw; logs the part displacement during the retract (default off = unchanged)')
ap.add_argument('--open-hold-s', type=float, default=0.0, help='probe: hold the open hand still for this long after opening, logging the part origin (0 = off)')
ap.add_argument('--retreat-mm', type=float, default=18.0, help='clean retract: backoff distance (mm)')
ap.add_argument('--nudge-cap-N', type=float, default=5.0, help='abort the nudge if pad-part normal force exceeds this')
a = ap.parse_args()
if a.out.exists():
    sys.exit('choose a new output directory')
sys.path.insert(0, '/home/r2r/nissan-dec-wt-insert-plan')
from trimstack.grasp_bench import Bench, NAMES, Tq
from trimstack.job import ROOT
from trimstack import place_eval
sys.path.insert(0, '/home/r2r/nissan-dec-wt-insert-plan/tools/insert_study')
from grip_schedule import open_pose, close_pose, opposing_digit, grip_passed

pinch = json.loads(a.pinch.read_text())
cand = next(c for c in pinch['candidates'] if c['id'] == a.candidate)
piv = json.loads(a.pivot.read_text())
pc = next(c for c in piv['candidates'] if c['id'] == a.candidate)
if not a.allow_partial:
    assert pc.get('path_complete'), 'pivot path not complete (stopped at %s)' % pc.get('stopped_at')
pivot_steps = pc['steps'] if pc.get('path_complete') else pc['steps'][:int(pc.get('stopped_at') or 0)]
rest0 = np.asarray(pinch['rest_world_m_wxyz'], float)
centre = np.asarray(pinch['slot_centre_m'], float)
rel = json.loads(a.release_json.read_text())
rest_end = np.asarray(next(r['final_pose_m_wxyz'] for c in rel['cases'] if c['trailing_end_x_mm'] == -20.0 for r in c['runs'][:1]), float)
Twp = np.asarray(cand['T_wrist_part'], float)                      # inv(wrist) @ part, bench frame
op = np.array([cand['open'][k] for k in NAMES])
cl = np.array([cand['close'][k] for k in NAMES])

b = Bench(ROOT, 'part1', spec={'source_slot': 'D01', 'rack_index': 1, 'quat_wxyz': rest0[3:7].tolist(), 'rack_full': True})
m, d = b.m, b.d
if a.open_extra:
    _lo = np.array([m.jnt_range[m.joint(k).id][0] for k in NAMES]); _hi = np.array([m.jnt_range[m.joint(k).id][1] for k in NAMES])
    op = open_pose(op, cl, a.open_extra, _lo, _hi)
DT = m.opt.timestep
rng = np.random.default_rng(a.seed) if a.seed is not None else None
part_rest = np.r_[rest0[:3] - centre, rest0[3:7]]
d.qpos[-7:] = part_rest
d.qvel[:] = 0.0
b.T = Tq(d.qpos[-7:])
mj.mj_forward(m, d)
Rot_rest = Rot.from_quat(np.r_[rest0[4:7], rest0[3]])
R_ref = Rot.from_quat(np.r_[rest_end[4:7], rest_end[3]])          # release-map -20 rest orientation (reference)

def wrist_for(p_bench, R):
    T = np.eye(4); T[:3, :3] = R.as_matrix(); T[:3, 3] = p_bench
    W = T @ np.linalg.inv(Twp)
    return np.r_[W[:3, 3], Rot.from_matrix(W[:3, :3]).as_quat()[[3, 0, 1, 2]]]

h_grasp = wrist_for(part_rest[:3], Rot_rest)
if rng is not None:
    dp = rng.uniform(-1e-3, 1e-3, 3); dp[2] = 0.0
    dang = rng.uniform(-np.deg2rad(1), np.deg2rad(1))
    h_grasp = h_grasp.copy(); h_grasp[:2] += dp[:2]
    ang = Rot.from_quat(np.r_[h_grasp[4:7], h_grasp[3]]) * Rot.from_rotvec([0, 0, dang])
    h_grasp[3:] = ang.as_quat()[[3, 0, 1, 2]]
h_pre = h_grasp.copy(); h_pre[0] -= 0.12
d.qpos[:7] = h_pre
d.qpos[b.qi] = op
mj.mj_forward(m, d)

hist_t, hist_q = [], []
t_clock = 0.0
def fixture(p, q):
    global t_clock
    if not (np.all(np.isfinite(p)) and np.all(np.isfinite(q))):
        raise RuntimeError('non-finite wrist or finger command (wrist %s, fingers %s); run aborted, not clamped' % (np.isfinite(p).tolist(), np.isfinite(q).tolist()))
    b.step(p, q)
    t_clock += DT
    if not hist_t or t_clock - hist_t[-1] >= 0.01 - 1e-9:
        hist_t.append(t_clock); hist_q.append(d.qpos[-7:].copy())

def drive(seconds, p_fn, q_fn):
    n = max(1, int(round(seconds / DT)))
    for k in range(n):
        f = (k + 1) / n
        fixture(p_fn(f), q_fn(f))

def lerp(a0, a1):
    """Wrist pose interpolation: linear position, sign-aligned and renormalised quaternion (wxyz)."""
    if np.dot(a0[3:], a1[3:]) < 0:
        a1 = a1.copy(); a1[3:] *= -1.0
    def f_(f):
        v_ = a0 + (a1 - a0) * f
        v_[3:] /= np.linalg.norm(v_[3:])
        return v_
    return f_

_scratch = mj.MjData(m)
def pad_positions(h, q):
    """Pad centres (bench frame) for a wrist h and finger q, from a scratch MjData (the live state is not touched)."""
    _scratch.qpos[:] = d.qpos
    _scratch.qpos[:7] = h
    _scratch.qpos[b.qi] = q
    mj.mj_fwdPosition(m, _scratch)
    return [np.array(_scratch.geom_xpos[g]).copy() for g in b.curr]

def part_now():
    return d.qpos[-7:].copy()

def contact_normals():
    out = {'thumb': 0.0, 'index': 0.0, 'middle': 0.0}
    names = ['thumb', 'index', 'middle']
    pad = {int(g): names[i] for i, g in enumerate(b.curr)}
    part_g = set(np.where(b.groups == 5)[0].tolist())
    f6 = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        for g_pad, nm in pad.items():
            if (c.geom1 == g_pad and c.geom2 in part_g) or (c.geom2 == g_pad and c.geom1 in part_g):
                mj.mj_contactForce(m, d, i, f6)
                out[nm] += abs(float(f6[0]))
    return {k: round(v_, 3) for k, v_ in out.items()}

def rack_contacts():
    """Part-rack normal force and hand-rack contact count/force (evaluation logging only)."""
    rack_g = set(np.where(b.groups == 0)[0].tolist())
    part_g = set(np.where(b.groups == 5)[0].tolist())
    hand_g = set(np.where((b.groups >= 1) & (b.groups <= 4))[0].tolist())
    f6 = np.zeros(6); part_rack = 0.0; hand_rack = 0.0; n_hand = 0; by_geom = {}
    for i in range(d.ncon):
        c = d.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in rack_g and g2 in part_g) or (g2 in rack_g and g1 in part_g):
            mj.mj_contactForce(m, d, i, f6); part_rack += abs(float(f6[0]))
            rg = g1 if g1 in rack_g else g2
            nm = mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM, rg) or str(rg)
            by_geom[nm] = round(by_geom.get(nm, 0.0) + abs(float(f6[0])), 3)
        elif (g1 in rack_g and g2 in hand_g) or (g2 in rack_g and g1 in hand_g):
            mj.mj_contactForce(m, d, i, f6); hand_rack += abs(float(f6[0])); n_hand += 1
    return dict(part_rack_N=round(part_rack, 3), hand_rack_N=round(hand_rack, 3), hand_rack_contacts=n_hand, part_rack_by_geom=by_geom)

def pose_log(plan_p=None, plan_R=None):
    """Evaluation logging only (read-only): part and hand poses (bench frame), pad centroids, rack and hand-rack contact points with normal forces.
    Note: qpos is one physics step ahead of geom_xpos and contact positions (1 ms); the wrist body is the hand pose, not a palm/TCP pose."""
    qp = part_now()
    rack_g = set(np.where(b.groups == 0)[0].tolist())
    part_g = set(np.where(b.groups == 5)[0].tolist())
    hand_g = set(np.where((b.groups >= 1) & (b.groups <= 4))[0].tolist())
    f6 = np.zeros(6); rc = []
    for i in range(d.ncon):
        c = d.contact[i]; g1, g2 = int(c.geom1), int(c.geom2)
        kind = None
        if (g1 in rack_g and g2 in part_g) or (g2 in rack_g and g1 in part_g):
            kind = 'part_rack'
        elif (g1 in rack_g and g2 in hand_g) or (g2 in rack_g and g1 in hand_g):
            kind = 'hand_rack'
        if kind is not None:
            mj.mj_contactForce(m, d, i, f6)
            rc.append(dict(kind=kind, pos_mm=[round(1e3 * float(v), 2) for v in c.pos], N=round(abs(float(f6[0])), 3), geoms=[g1, g2]))
    pads = {nm: [round(1e3 * float(v), 2) for v in d.geom_xpos[int(g)]] for nm, g in zip(['thumb', 'index', 'middle'], b.curr)}
    out = dict(part_pos_mm=[round(1e3 * float(v), 3) for v in qp[:3]], part_quat_wxyz=[round(float(v), 6) for v in qp[3:7]],
               hand_pos_mm=[round(1e3 * float(v), 3) for v in d.qpos[:3]], hand_quat_wxyz=[round(float(v), 6) for v in d.qpos[3:7]],
               pads_mm=pads, contacts=rc)
    if plan_p is not None:
        out['plan_pos_mm'] = [round(1e3 * float(v), 3) for v in plan_p]
        out['plan_quat_wxyz'] = [round(float(v), 6) for v in plan_R.as_quat()[[3, 0, 1, 2]]]
    return out

def hand_touch_part():
    part_g = set(np.where(b.groups == 5)[0].tolist())
    hand_g = set(np.where((b.groups >= 1) & (b.groups <= 4))[0].tolist())
    for i in range(d.ncon):
        c = d.contact[i]
        if (c.geom1 in hand_g and c.geom2 in part_g) or (c.geom2 in hand_g and c.geom1 in part_g):
            return True
    return False

def tail_x_mm(qp):
    R = Rot.from_quat(np.r_[qp[4:7], qp[3]]).as_matrix()
    return 1e3 * float((b.verts @ R.T + qp[:3])[:, 0].min())

def ori(qp):
    """Orientation of the part relative to the release-map -20 rest: roll, pitch, yaw (deg, xyz intrinsic) and angle."""
    Rp = Rot.from_quat(np.r_[qp[4:7], qp[3]])
    rel_ = R_ref.inv() * Rp
    r_, p_, y_ = rel_.as_euler('XYZ', degrees=True)          # intrinsic (uppercase)
    return dict(roll_deg=round(float(r_), 2), pitch_deg=round(float(p_), 2), yaw_deg=round(float(y_), 2),
                angle_deg=round(float(np.degrees(rel_.magnitude())), 2))

ori_log = {}
def log_ori(tag):
    ori_log[tag] = dict(ori(part_now()), tail_x_mm=round(tail_x_mm(part_now()), 2),
                        origin_bench_mm=np.round(1e3 * part_now()[:3], 2).tolist(), normal_N=contact_normals())

log = dict(label=a.label, candidate=a.candidate, variant=a.variant, seed=a.seed, hold_s=a.hold_s, steps=[],
           close_order=a.close_order, open_extra=a.open_extra, open_used_rad=[round(float(v), 4) for v in op],
           plan_shift_mm=list(a.plan_shift_mm), abort_mm=a.abort_mm)

# ---- A. approach (fingers open), 1.0 s
drive(1.0, lerp(h_pre, h_grasp), lambda f: op)
# ---- B. close to the candidate targets over 1.0 s, hold 1.0 s
drive(1.0, lambda f: h_grasp, lambda f: close_pose(f, a.close_order, op, cl))
drive(1.0, lambda f: h_grasp, lambda f: cl)
p_grasp_part = part_now().copy()
log['after_close'] = dict(pose=pose_log(), normal_N=contact_normals(), part_origin_mm=np.round(1e3 * (p_grasp_part[:3] - part_rest[:3]), 2).tolist(),
                          tail_x_mm=round(tail_x_mm(p_grasp_part), 2), contacts=rack_contacts())
# grip assertion (before any path motion): thumb and the opposing digit each >= grip_min_N
_digits = cand.get('digits') or cand.get('contact_digits')
if _digits is None:
    _scr = json.loads((a.pinch.parent / 'pinch_rack_screen.json').read_text())
    _digits = next(c_ for c_ in _scr['candidates'] if c_['id'] == a.candidate)['digits']
opp_d = opposing_digit(_digits)
grip_ok = grip_passed(log['after_close']['normal_N'], opp_d, a.grip_min_N)
grip_abort = a.close_order == 'opp_first' and not grip_ok      # the assertion gates the path only for the opposed grip; default runs keep their behaviour
log['grip_check'] = dict(opp_digit=opp_d, threshold_N=a.grip_min_N, thumb_N=log['after_close']['normal_N']['thumb'],
                         opp_N=log['after_close']['normal_N'][opp_d], passed=grip_ok, enforced=a.close_order == 'opp_first')
# ---- C. pivot path
Rend = Rot.from_quat(np.r_[rest_end[4:7], rest_end[3]])
slerp = Slerp([0.0, 1.0], Rot.concatenate([Rot_rest, Rend]))
path = [(np.asarray(s['origin_mm'], float) * 1e-3 - centre, slerp(float(s['t']))) for s in pivot_steps]
if grip_abort:
    path = []                                   # abort: the path is not run without the opposed grip
_shift = np.asarray(a.plan_shift_mm, float) * 1e-3
path = [(p_ + _shift, R_) for p_, R_ in path]   # shift stored in path so every later reader (closed loop, logged errors) sees the commanded pose
if a.lag_ff_json is not None and path:
    _tbl = json.loads(a.lag_ff_json.read_text())['steps']
    assert len(_tbl) == len(path), 'lag table length %d != path %d' % (len(_tbl), len(path))
    path = [(p_, R_ * Rot.from_rotvec(-np.asarray(_tbl[i]['rel_rotvec_rad'], float))) for i, (p_, R_) in enumerate(path)]
prev = h_grasp
fail = None
for i, (p_k, R_k) in enumerate(path):
    wk = wrist_for(p_k, R_k)
    drive(a.step_s, lerp(prev, wk), lambda f: cl)
    prev = wk
    qp = part_now()
    # EVALUATOR ABORT: stop when the sim part leaves the commanded pose by more than 20 mm (sim truth, not a policy input)
    err = 1e3 * float(np.linalg.norm(qp[:3] - p_k))
    log['steps'].append(dict(k=i, t=round(float(pc['steps'][i]['t']), 3), origin_err_mm=round(err, 2), pose=pose_log(p_k, R_k),
                             tail_x_mm=round(tail_x_mm(qp), 2), normal_N=contact_normals(), **rack_contacts()))
    if err > a.abort_mm:
        fail = dict(step=i, reason='part did not follow the fixture, origin error %.1f mm' % err)
        break
log['path_failure'] = fail
log['path_steps_run'] = len(path)
log['pivot_complete'] = bool(pc.get('path_complete'))
if path:
    log['commanded_end_orientation_vs_rest_deg'] = round(float(np.degrees((path[-1][1].inv() * R_ref).magnitude())), 6)
if not path and grip_abort:
    log['path_failure'] = dict(step=None, reason='grip check failed before the path (thumb %.2f N, %s %.2f N; need %.1f N each); path not run' % (
        log['grip_check']['thumb_N'], opp_d, log['grip_check']['opp_N'], a.grip_min_N))
    fail = log['path_failure']
elif not path:
    log['path_failure'] = dict(step=0, reason='kinematic pivot path has no steps (stopped at %s)' % pc.get('stopped_at'))
    fail = log['path_failure']
if fail is None:
    log_ori('path_end')
    # ---- closed-loop path-end correction (labelled pose stand-in: the measured sim pose plays the camera estimate)
    if a.closed_loop > 0 and pc.get('path_complete'):
        def to4(pos, R_):
            T_ = np.eye(4); T_[:3, :3] = R_.as_matrix(); T_[:3, 3] = pos; return T_
        P_cmd = to4(path[-1][0], path[-1][1])
        if a.cl_target == 'init':
            # release-map initial pose (release_map.py: base + placed(roll90, trailing x -20, side 0, z +2 mm)), world (0.20579, -0.2475, 1.117192)
            P_ref = to4(np.array([0.20579, -0.2475, 1.117192]) - centre, Rot.from_quat([0.7071067811865476, 0, 0, 0.7071067811865476]))
        else:
            P_ref = to4(rest_end[:3] - centre, R_ref)
        for it in range(a.closed_loop):
            qm = part_now()
            P_meas = to4(qm[:3], Rot.from_quat(np.r_[qm[4:7], qm[3]]))
            P_new = P_ref @ np.linalg.inv(P_meas) @ P_cmd
            dt_mm = 1e3 * float(np.linalg.norm(P_new[:3, 3] - P_cmd[:3, 3]))
            dr_deg = float(np.degrees(Rot.from_matrix(P_cmd[:3, :3].T @ P_new[:3, :3]).magnitude()))
            capped = False
            if dt_mm > 10.0 or dr_deg > 5.0:
                capped = True
                f_ = min(1.0, 10.0 / max(dt_mm, 1e-9), 5.0 / max(dr_deg, 1e-9))
                P_new[:3, 3] = P_cmd[:3, 3] + f_ * (P_new[:3, 3] - P_cmd[:3, 3])
                rel_R = Rot.from_matrix(P_cmd[:3, :3].T @ P_new[:3, :3]).as_rotvec() * f_
                P_new[:3, :3] = P_cmd[:3, :3] @ Rot.from_rotvec(rel_R).as_matrix()
            P_cmd = P_new
            wk = wrist_for(P_cmd[:3, 3], Rot.from_matrix(P_cmd[:3, :3]))
            drive(1.0, lerp(prev, wk), lambda f: cl)
            drive(0.5, lambda f: wk, lambda f: cl)
            prev = wk
            log.setdefault('closed_loop', []).append(dict(iter=it, correction_t_mm=round(dt_mm, 2), correction_rot_deg=round(dr_deg, 2), capped=capped))
            log_ori('cl_iter_%d' % it)

    def release_open(h_end):
        drive(1.0, lambda f: h_end, lambda f: cl + f * (op - cl))
        drive(0.5, lambda f: h_end, lambda f: op)
        log_ori('after_open')                            # logging only (read-only)
        if a.open_hold_s > 0:
            o0 = part_now()[:3].copy(); hold_log = []
            for _k in range(int(round(a.open_hold_s / 0.25))):
                drive(0.25, lambda f: h_end, lambda f: op)
                hold_log.append(dict(t=round((_k + 1) * 0.25, 2), origin_mm=np.round(1e3 * (part_now()[:3] - o0), 2).tolist()))
            log['open_hold'] = dict(hold_s_requested=a.open_hold_s, hold_s_run=round(0.25 * len(hold_log), 2), hand_fixed=True, origin_shift_mm=hold_log)
        h_start = h_end
        part_before_retract = part_now()[:3].copy()          # baseline before ANY hand motion after opening (backoff included)
        if a.clean_retract:
            assert a.variant == 'release_no_push' and a.closed_loop == 0, '--clean-retract is validated only for release_no_push without --closed-loop (planned centre = path end)'
            # back the hand off the part along the mean outward pad direction, from the PLANNED centre (path end), before withdrawing
            pads_r = np.asarray(pad_positions(h_end, op), float)
            n_out = pads_r.mean(axis=0) - path[-1][0]
            assert np.linalg.norm(n_out) >= 0.003, 'clean retract: pad mean too close to the planned centre for a direction (%.4f m)' % np.linalg.norm(n_out)
            n_out = n_out / np.linalg.norm(n_out)
            h_start = h_end.copy(); h_start[:3] += n_out * a.retreat_mm * 1e-3
            drive(0.8, lerp(h_end, h_start), lambda f: op)
        h_out = h_start.copy(); h_out[0] -= 0.12         # out of the mouth (-x), as the approach came in
        drive(1.0, lerp(h_start, h_out), lambda f: op)
        log_ori('after_retract')                         # logging only (read-only)
        log['retract_disp_mm'] = dict(clean=bool(a.clean_retract), part_displacement_mm=np.round(1e3 * (part_now()[:3] - part_before_retract), 2).tolist(),
                                      magnitude_mm=round(1e3 * float(np.linalg.norm(part_now()[:3] - part_before_retract)), 2))
        drive(1.0, lambda f: h_out, lambda f: op)
        return h_out

    if a.variant == 'grasp_push':
        h_end = prev.copy()                                # release at the commanded wrist (no sim-state read)
        drive(1.0, lambda f: h_end, lambda f: cl + f * (op - cl))
        drive(0.5, lambda f: h_end, lambda f: op)
        log['after_open'] = dict(part_origin_minus_commanded_end_mm=np.round(1e3 * (part_now()[:3] - path[-1][0]), 2).tolist(),
                                 tail_x_mm=round(tail_x_mm(part_now()), 2), normal_N=contact_normals())
        h_ret = h_end.copy(); h_ret[0] -= 0.12
        drive(1.0, lerp(h_end, h_ret), lambda f: op)
        # PERCEPTION STAND-IN: the re-grasp pose and the travel read the measured part pose (sim state)
        p_fin = part_now().copy()
        h_fin = wrist_for(p_fin[:3], Rot.from_quat(np.r_[p_fin[4:7], p_fin[3]]))
        drive(1.0, lerp(h_ret, h_fin), lambda f: op)
        drive(0.5, lambda f: h_fin, lambda f: op + f * (cl - op))
        drive(0.5, lambda f: h_fin, lambda f: cl)
        tail0 = tail_x_mm(part_now())
        travel = max(0.0, a.push_to_mm - tail0) * 1e-3
        T = travel / (a.push_speed_mm_s * 1e-3) if travel > 0 else 0.0
        if T > 0:
            drive(T, lambda f: h_fin + np.r_[travel * f, 0, 0, 0, 0, 0, 0], lambda f: cl)
        h_last = h_fin.copy(); h_last[0] += travel
        drive(1.5, lambda f: h_last, lambda f: cl)
        log['finish_push'] = dict(tail_before_mm=round(tail0, 2), travel_mm=round(1e3 * travel, 2), time_s=round(T, 2),
                                  tail_x_after_mm=round(tail_x_mm(part_now()), 2), normal_N=contact_normals())
        log_ori('after_push')
        h_out = release_open(h_last)


    elif a.variant == 'release_no_push':
        h_out = release_open(prev.copy())

    elif a.variant == 'hold_rest_release':
        drive(a.hold_s, lambda f: prev.copy(), lambda f: cl)
        log_ori('after_hold')
        h_out = release_open(prev.copy())

    elif a.variant == 'release_fingertip_push':
        h_out = release_open(prev.copy())
        log_ori('after_release')
        # PERCEPTION STAND-IN: the push target reads the measured part pose (sim state)
        p_now = part_now().copy()
        Rp = Rot.from_quat(np.r_[p_now[4:7], p_now[3]]).as_matrix()
        pts = (b.verts @ Rp.T) + p_now[:3]
        xmin = pts[:, 0].min()
        face = pts[pts[:, 0] <= xmin + 0.005]
        target = np.array([xmin, face[:, 1].mean(), face[:, 2].mean()])
        # pick the open digit pad nearest the target (wrist translated, orientation kept)
        pads_xyz = pad_positions(h_out, op)
        best = None
        for j, g in enumerate(b.curr):
            pos = pads_xyz[j]
            r_pad = float(m.geom_size[g][0])
            want = target - np.array([r_pad + 0.0015, 0.0, 0.0])
            delta = want - pos
            dist = float(np.linalg.norm(delta))
            if best is None or dist < best[0]:
                best = (dist, j, delta, r_pad)
        dist, j_best, delta, r_pad = best
        h_push0 = h_out.copy(); h_push0[:3] += delta
        gap = 0.0015                                   # the pad starts 1.5 mm behind the face: travel must cover it
        log['push_setup'] = dict(digit=['thumb', 'index', 'middle'][j_best], pad_translation_mm=np.round(1e3 * delta, 2).tolist(),
                                 pad_to_target_before_mm=round(1e3 * dist, 2), pad_radius_mm=round(1e3 * r_pad, 2))
        drive(1.0, lerp(h_out, h_push0), lambda f: op)
        tail0 = tail_x_mm(part_now())
        travel = max(0.0, a.push_to_mm - tail0) * 1e-3 + gap
        T = travel / (a.push_speed_mm_s * 1e-3) if travel > 0 else 0.0
        if T > 0:
            drive(T, lambda f: h_push0 + np.r_[travel * f, 0, 0, 0, 0, 0, 0], lambda f: op)
        h_last = h_push0.copy(); h_last[0] += travel
        drive(1.0, lambda f: h_last, lambda f: op)
        log['finish_push'] = dict(open_fingertip=log['push_setup']['digit'], tail_before_mm=round(tail0, 2), travel_mm=round(1e3 * travel, 2),
                                  time_s=round(T, 2), tail_x_after_mm=round(tail_x_mm(part_now()), 2), normal_N=contact_normals())
        log_ori('after_push')
        h_out = h_last.copy(); h_out[0] -= 0.12
        drive(1.0, lerp(h_last, h_out), lambda f: op)
        drive(1.0, lambda f: h_out, lambda f: op)

    # ---- optional bounded nudge toward -Y after release. The open digit pad nearest the +Y side is placed 1.5 mm outside
    # the part's +Y face at its x and z centre (commanded; the fixture stops where the rack or the part blocks it), then
    # the wrist moves -Y in steps while the pad normal force is checked against --nudge-cap-N.
    # PERCEPTION STAND-IN: the face position reads the measured part pose (sim state).
    if a.nudge_mm > 0:
        qn = part_now()
        Rn = Rot.from_quat(np.r_[qn[4:7], qn[3]]).as_matrix()
        pts = b.verts @ Rn.T + qn[:3]
        ymax_face = pts[:, 1].max()
        side = pts[pts[:, 1] >= ymax_face - 0.005]
        xc, zc = side[:, 0].mean(), side[:, 2].mean()
        pads0 = pad_positions(h_out, op)
        j_nud = int(np.argmax([p_[1] for p_ in pads0]))
        r_pad = float(m.geom_size[b.curr[j_nud]][0])
        target = np.array([xc, ymax_face + r_pad + 0.0015, zc])
        h_face = h_out.copy(); h_face[:3] += target - pads0[j_nud]
        drive(1.0, lerp(h_out, h_face), lambda f: op)
        pad_key = ['thumb', 'index', 'middle'][j_nud]
        pad_reached = pad_positions(h_face, op)[j_nud]
        h_cur = h_face.copy()
        cap_hit = None
        steps_nudge = 0
        for k_n in range(10):
            h_n = h_cur.copy(); h_n[1] -= a.nudge_mm * 1e-3 / 10
            drive(0.1, lerp(h_cur, h_n), lambda f: op)
            h_cur = h_n
            steps_nudge = k_n + 1
            fz = contact_normals()
            if fz[pad_key] > a.nudge_cap_N:
                cap_hit = dict(step=k_n, pad=pad_key, normal_N=fz[pad_key])
                break
        drive(1.0, lambda f: h_cur, lambda f: op)
        log['nudge'] = dict(open_pad=pad_key, pad_radius_mm=round(1e3 * r_pad, 2), ymax_face_mm=round(1e3 * ymax_face, 2),
                            face_target_mm=np.round(1e3 * target, 2).tolist(),
                            pad_commanded_mm=np.round(1e3 * (target), 2).tolist(),
                            pad_reached_mm=np.round(1e3 * pad_reached, 2).tolist(),
                            commanded_nudge_mm=a.nudge_mm, steps_run=steps_nudge, cap_hit=cap_hit,
                            normal_N=contact_normals(), part_origin_mm=np.round(1e3 * part_now()[:3], 2).tolist(),
                            ori=ori(part_now()))
        h_out = h_cur.copy()

    # ---- optional tip-up primitive (development). PLANNING INPUT: the nominal upright release-map pose (rest_end, R_ref)
    # and the part mesh only; sim truth is read after the fact for logging/scoring.
    if a.tipup_mm > 0 and a.tipup_mode == 'top':
        assert a.tipup_step_mm > 0 and a.nudge_mm == 0, 'top tip-up needs a positive step and is not combined with --nudge-mm'
        # top drag (development). PLANNING INPUT: nominal upright pose + mesh only.
        pts_n = b.verts @ R_ref.as_matrix().T + (rest_end[:3] - centre)
        zmax_n = pts_n[:, 2].max()
        top = pts_n[pts_n[:, 2] >= zmax_n - 0.008]
        top_neg = top[top[:, 1] <= np.quantile(top[:, 1], 0.25)]         # top face near the -Y wall
        j_tip = 1; pad_key = 'index'
        r_pad = float(m.geom_size[b.curr[j_tip]][0])
        tgt = np.array([top_neg[:, 0].mean(), top_neg[:, 1].mean(), zmax_n + r_pad + 0.0015])
        h_t = h_out.copy(); h_t[:3] += tgt - pad_positions(h_out, op)[j_tip]
        h_app = h_t.copy(); h_app[2] += 0.02
        drive(1.0, lerp(h_out, h_app), lambda f: op)
        drive(0.5, lerp(h_app, h_t), lambda f: op)
        h_cur = h_t.copy(); press = dict(cap_N=a.tipup_press_cap_N, contact_mm=None, cap_hit=None)
        for _ in range(12):                                                 # descend in 0.5 mm steps until light contact
            h_n = h_cur.copy(); h_n[2] -= 0.0005
            drive(0.2, lerp(h_cur, h_n), lambda f: op); h_cur = h_n
            fz = contact_normals()
            if fz[pad_key] > a.tipup_press_cap_N:
                press['cap_hit'] = fz[pad_key]; break
            if fz[pad_key] >= 2.0:
                press['contact_mm'] = round(1e3 * (h_t[2] - h_cur[2]), 2); break
        drag = []; cap_hit = None
        if press['contact_mm'] is not None and press['cap_hit'] is None:
            for k_t in range(int(np.ceil(a.tipup_mm / a.tipup_step_mm - 1e-9))):
                h_n = h_cur.copy(); h_n[1] += min(a.tipup_step_mm, a.tipup_mm - a.tipup_step_mm * k_t) * 1e-3
                drive(0.5, lerp(h_cur, h_n), lambda f: op); h_cur = h_n
                fz = contact_normals()
                drag.append(dict(k=k_t, dragged_mm=round(min(a.tipup_step_mm * (k_t + 1), a.tipup_mm), 2), index_N=fz[pad_key],
                                 rack=rack_contacts(), part_origin_mm=np.round(1e3 * part_now()[:3], 2).tolist(), ori=ori(part_now())))
                if fz[pad_key] > a.tipup_press_cap_N:
                    cap_hit = dict(step=k_t, normal_N=fz[pad_key]); break
        drive(0.5, lambda f: h_cur, lambda f: op)
        h_r = h_cur.copy(); h_r[2] += 0.03
        drive(1.0, lerp(h_cur, h_r), lambda f: op)
        h_out = h_r.copy()
        log['tipup'] = dict(mode='top', target_bench_mm=np.round(1e3 * tgt, 2).tolist(), top_vertices=int(len(top_neg)),
                            planned_from='nominal upright release-map pose and mesh', press=press, drag=drag, cap_hit=cap_hit,
                            cap_N=a.tipup_press_cap_N, step_mm=a.tipup_step_mm, max_dragged_mm=a.tipup_mm,
                            final_ori=ori(part_now()), final_part_origin_mm=np.round(1e3 * part_now()[:3], 2).tolist())
    if a.tipup_mm > 0 and a.tipup_mode == 'side':
        assert a.tipup_step_mm > 0 and a.nudge_mm == 0, 'tip-up needs a positive step and is not combined with --nudge-mm (the nudge leaves the pad on the +Y face)'
        pts_n = b.verts @ R_ref.as_matrix().T + (rest_end[:3] - centre)
        ymin_n = pts_n[:, 1].min()
        face = pts_n[pts_n[:, 1] <= ymin_n + 0.008]                       # the leaning (-Y) face of the nominal pose
        edge = face[face[:, 2] >= np.quantile(face[:, 2], 0.75)]          # its upper quarter in z = the upper edge
        n_edge = int(len(edge))
        j_tip = 1                                        # index digit in ['thumb', 'index', 'middle']
        pad_key = 'index'
        r_pad = float(m.geom_size[b.curr[j_tip]][0])
        tgt = np.array([edge[:, 0].mean(), ymin_n - r_pad - 0.0015, edge[:, 2].mean()])
        h_t = h_out.copy(); h_t[:3] += tgt - pad_positions(h_out, op)[j_tip]
        h_app = h_t.copy(); h_app[1] -= 0.005
        drive(1.0, lerp(h_out, h_app), lambda f: op)
        drive(0.5, lerp(h_app, h_t), lambda f: op)
        tip_approach = dict(pad_cmd_mm=np.round(1e3 * pad_positions(h_t, op)[j_tip], 2).tolist(), target_mm=np.round(1e3 * tgt, 2).tolist(),
                            part_origin_mm=np.round(1e3 * part_now()[:3], 2).tolist(), contacts=rack_contacts(), normal_N=contact_normals(),
                            hand_cmd_mm=np.round(1e3 * h_t[:3], 2).tolist())
        h_cur = h_t.copy(); tip_steps = []; cap_hit = None
        n_tip = int(np.ceil(a.tipup_mm / a.tipup_step_mm - 1e-9))
        for k_t in range(n_tip):
            h_n = h_cur.copy(); h_n[1] += min(a.tipup_step_mm, a.tipup_mm - a.tipup_step_mm * k_t) * 1e-3
            drive(0.5, lerp(h_cur, h_n), lambda f: op)
            h_cur = h_n
            fz = contact_normals()
            tip_steps.append(dict(k=k_t, pushed_mm=round(min(a.tipup_step_mm * (k_t + 1), a.tipup_mm), 2), index_N=fz[pad_key],
                                  part_origin_mm=np.round(1e3 * part_now()[:3], 2).tolist(), ori=ori(part_now())))
            if fz[pad_key] > a.tipup_cap_N:
                cap_hit = dict(step=k_t, normal_N=fz[pad_key]); break
        drive(0.5, lambda f: h_cur, lambda f: op)
        h_r = h_cur.copy(); h_r[1] -= 0.03
        drive(1.0, lerp(h_cur, h_r), lambda f: op)
        h_out = h_r.copy()
        log['tipup'] = dict(approach=tip_approach, target_bench_mm=np.round(1e3 * tgt, 2).tolist(), edge_vertices=n_edge, planned_from='nominal upright release-map pose and mesh',
                            steps=tip_steps, cap_hit=cap_hit, cap_N=a.tipup_cap_N, step_mm=a.tipup_step_mm,
                            max_pushed_mm=a.tipup_mm, commanded_steps=n_tip, retract_mm=30.0, final_ori=ori(part_now()),
                            final_part_origin_mm=np.round(1e3 * part_now()[:3], 2).tolist())
    log_ori('final')
    log['ori'] = ori_log
    log['final_tail_x_mm'] = round(tail_x_mm(part_now()), 2)
    log['robot_touching_final'] = hand_touch_part()

if fail is None and pc.get('path_complete') and hist_t[-1] - hist_t[0] >= 0.5:
    scene_slot = json.loads((ROOT / 'scene.json').read_text())['racks'][1]['slots']
    slot = next(s_ for s_ in scene_slot if s_['id'] == 'D01')
    world_q = np.asarray(hist_q, float).copy(); world_q[:, :3] += centre
    log['place_eval'] = place_eval.score(b.verts, np.asarray(hist_t), world_q, slot, slots=scene_slot,
                                         robot_touching=hand_touch_part(),
                                         warnings=int(sum(d.warning[i].number for i in range(len(d.warning)))))
elif grip_abort:
    log['place_eval'] = 'not scored: grip check failed before the path (opp_first)'
else:
    log['place_eval'] = 'not scored: path failed or pivot path incomplete (kinematic stop at %s)' % pc.get('stopped_at')
log['warnings'] = int(sum(d.warning[i].number for i in range(len(d.warning))))
log['sim_time_s'] = round(t_clock, 2)
out = a.out
out.mkdir(parents=True)
(out / (a.label + '.json')).write_text(json.dumps(log, indent=1, default=float))
print(json.dumps({k: log.get(k) for k in ('path_failure', 'ori', 'finish_push', 'place_eval')}, default=float)[:2500], flush=True)
