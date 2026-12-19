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
a = ap.parse_args()
if a.out.exists():
    sys.exit('choose a new output directory')
sys.path.insert(0, '/home/r2r/nissan-dec-wt-insert-plan')
from trimstack.grasp_bench import Bench, NAMES, Tq
from trimstack.job import ROOT
from trimstack import place_eval

pinch = json.loads(a.pinch.read_text())
cand = next(c for c in pinch['candidates'] if c['id'] == a.candidate)
piv = json.loads(a.pivot.read_text())
pc = next(c for c in piv['candidates'] if c['id'] == a.candidate)
assert pc.get('path_complete'), 'pivot path not complete (stopped at %s)' % pc.get('stopped_at')
rest0 = np.asarray(pinch['rest_world_m_wxyz'], float)
centre = np.asarray(pinch['slot_centre_m'], float)
rel = json.loads(a.release_json.read_text())
rest_end = np.asarray(next(r['final_pose_m_wxyz'] for c in rel['cases'] if c['trailing_end_x_mm'] == -20.0 for r in c['runs'][:1]), float)
Twp = np.asarray(cand['T_wrist_part'], float)                      # inv(wrist) @ part, bench frame
op = np.array([cand['open'][k] for k in NAMES])
cl = np.array([cand['close'][k] for k in NAMES])

b = Bench(ROOT, 'part1', spec={'source_slot': 'D01', 'rack_index': 1, 'quat_wxyz': rest0[3:7].tolist(), 'rack_full': True})
m, d = b.m, b.d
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

log = dict(label=a.label, candidate=a.candidate, variant=a.variant, seed=a.seed, hold_s=a.hold_s, steps=[])

# ---- A. approach (fingers open), 1.0 s
drive(1.0, lerp(h_pre, h_grasp), lambda f: op)
# ---- B. close to the candidate targets over 1.0 s, hold 1.0 s
drive(1.0, lambda f: h_grasp, lambda f: op + f * (cl - op))
drive(1.0, lambda f: h_grasp, lambda f: cl)
p_grasp_part = part_now().copy()
log['after_close'] = dict(normal_N=contact_normals(), part_origin_mm=np.round(1e3 * (p_grasp_part[:3] - part_rest[:3]), 2).tolist(),
                          tail_x_mm=round(tail_x_mm(p_grasp_part), 2))
# ---- C. pivot path
Rend = Rot.from_quat(np.r_[rest_end[4:7], rest_end[3]])
slerp = Slerp([0.0, 1.0], Rot.concatenate([Rot_rest, Rend]))
path = [(np.asarray(s['origin_mm'], float) * 1e-3 - centre, slerp(float(s['t']))) for s in pc['steps']]
prev = h_grasp
fail = None
for i, (p_k, R_k) in enumerate(path):
    wk = wrist_for(p_k, R_k)
    drive(a.step_s, lerp(prev, wk), lambda f: cl)
    prev = wk
    qp = part_now()
    # EVALUATOR ABORT: stop when the sim part leaves the commanded pose by more than 20 mm (sim truth, not a policy input)
    err = 1e3 * float(np.linalg.norm(qp[:3] - p_k))
    log['steps'].append(dict(k=i, t=round(float(pc['steps'][i]['t']), 3), origin_err_mm=round(err, 2),
                             tail_x_mm=round(tail_x_mm(qp), 2), normal_N=contact_normals()))
    if err > 20.0:
        fail = dict(step=i, reason='part did not follow the fixture, origin error %.1f mm' % err)
        break
log['path_failure'] = fail
log['commanded_end_orientation_vs_rest_deg'] = round(float(np.degrees((path[-1][1].inv() * R_ref).magnitude())), 6)
if fail is None:
    log_ori('path_end')

    def release_open(h_end):
        drive(1.0, lambda f: h_end, lambda f: cl + f * (op - cl))
        drive(0.5, lambda f: h_end, lambda f: op)
        h_out = h_end.copy(); h_out[0] -= 0.12           # out of the mouth (-x), as the approach came in
        drive(1.0, lerp(h_end, h_out), lambda f: op)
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

    log_ori('final')
    log['ori'] = ori_log
    log['final_tail_x_mm'] = round(tail_x_mm(part_now()), 2)
    log['robot_touching_final'] = hand_touch_part()

if fail is None and hist_t[-1] - hist_t[0] >= 0.5:
    scene_slot = json.loads((ROOT / 'scene.json').read_text())['racks'][1]['slots']
    slot = next(s_ for s_ in scene_slot if s_['id'] == 'D01')
    world_q = np.asarray(hist_q, float).copy(); world_q[:, :3] += centre
    log['place_eval'] = place_eval.score(b.verts, np.asarray(hist_t), world_q, slot, slots=scene_slot,
                                         robot_touching=hand_touch_part(), warnings=0)
else:
    log['place_eval'] = 'not scored: path failed'
log['warnings'] = int(sum(d.warning[i].number for i in range(len(d.warning))))
log['sim_time_s'] = round(t_clock, 2)
out = a.out
out.mkdir(parents=True)
(out / (a.label + '.json')).write_text(json.dumps(log, indent=1, default=float))
print(json.dumps({k: log.get(k) for k in ('path_failure', 'ori', 'finish_push', 'place_eval')}, default=float)[:2500], flush=True)
