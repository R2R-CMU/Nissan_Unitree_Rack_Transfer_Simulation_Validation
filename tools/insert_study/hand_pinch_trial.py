"""Real-hand tail pinch trial on the Bench (released Dex3 MJCF, force-limited six-axis fixture, gravity, contacts).

Scene: destination rack D01 (all contact geoms, as in the settle-study rest) with part1 free at the -90 tail-down rest
(release_map / pinch JSON). The hand is the Bench hand with its real finger actuators (joint force limits as the Bench
defines them) and real fingertip friction. The fixture is the Bench six-axis wrist (force limits 90 N / 5 N m).

Phases: approach from the pre-grasp (candidate wrist minus 0.12 m along +x, fingers open) to the candidate wrist; close
the fingers to the candidate targets; the fixture follows the wrist poses derived from the pivot path (wrist = part
target pose composed with the candidate's T_wrist_part; these are commanded fixture targets, not sim part poses);
open; retract 0.12 m; finish push to +6 mm (grasp push: the fingers re-grasp the tab at the final part pose, then the
fixture moves +x by the travel needed for the trailing end; no part trajectory is prescribed), then open, retract 0.12 m
(-x), hold, and settle with the hand clear before place_eval (evaluator truth only). --seed jitters the grasp wrist by up to 1 mm and 1 deg (approach-seed stand-in).

Usage: python -B tools/insert_study/hand_pinch_trial.py --pinch P.json --pivot V.json --candidate ID --out NEWDIR --label NAME [--seed N]
"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot, Slerp

ap = argparse.ArgumentParser()
ap.add_argument('--pinch', type=Path, required=True)
ap.add_argument('--pivot', type=Path, required=True)
ap.add_argument('--candidate', required=True)
ap.add_argument('--out', type=Path, required=True)
ap.add_argument('--label', required=True)
ap.add_argument('--seed', type=int, default=None)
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
rest0 = np.asarray(pinch['rest_world_m_wxyz'], float)
centre = np.asarray(pinch['slot_centre_m'], float)
rel = json.loads(a.release_json.read_text())
rest_end = np.asarray(next(r['final_pose_m_wxyz'] for c in rel['cases'] if c['trailing_end_x_mm'] == -20.0 for r in c['runs'][:1]), float)
Twp = np.asarray(cand['T_wrist_part'], float)                      # inv(wrist) @ part, bench frame
op = np.array([cand['open'][k] for k in NAMES])
cl = np.array([cand['close'][k] for k in NAMES])

# ---- bench: destination rack D01 (all contact geoms), part free at the rest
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

def wrist_for(p_bench, R):
    """Wrist pose (7 vector) so that the part sits at p_bench with orientation R (rigid grasp)."""
    T = np.eye(4); T[:3, :3] = R.as_matrix(); T[:3, 3] = p_bench
    W = T @ np.linalg.inv(Twp)
    return np.r_[W[:3, 3], Rot.from_matrix(W[:3, :3]).as_quat()[[3, 0, 1, 2]]]

h_grasp = wrist_for(part_rest[:3], Rot_rest)
if rng is not None:
    dp = rng.uniform(-1e-3, 1e-3, 3); dp[2] = 0.0
    dang = rng.uniform(-np.deg2rad(1), np.deg2rad(1))
    h_grasp = h_grasp.copy()
    h_grasp[:2] += dp[:2]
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
    """Wrist pose interpolation: linear position, renormalised quaternion (wxyz)."""
    if np.dot(a0[3:], a1[3:]) < 0:
        a1 = a1.copy(); a1[3:] *= -1.0
    def f_(f):
        v_ = a0 + (a1 - a0) * f
        v_[3:] /= np.linalg.norm(v_[3:])
        return v_
    return f_

log = dict(label=a.label, candidate=a.candidate, seed=a.seed, steps=[], pad_friction=[round(float(x), 4) for x in b.m.geom_friction[b.curr[0]]])

def part_now():
    return d.qpos[-7:].copy()

def contact_normals():
    """Normal force (N) per digit pad on the part, and the part-to-rack (group 0) normal total."""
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
    """True if any hand geom (groups 1 to 4) touches the part (group 5) at the current state."""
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

# ---- A. approach (fingers open), 1.0 s
drive(1.0, lerp(h_pre, h_grasp), lambda f: op)
log['after_approach'] = dict(part_origin_mm=np.round(1e3 * (part_now()[:3] + centre - (rest0[:3])), 2).tolist(),
                             normal_N=contact_normals())
# ---- B. close to the candidate targets over 1.0 s, hold 1.0 s
drive(1.0, lambda f: h_grasp, lambda f: op + f * (cl - op))
drive(1.0, lambda f: h_grasp, lambda f: cl)
p_grasp_part = part_now().copy()
log['after_close'] = dict(normal_N=contact_normals(), part_origin_mm=np.round(1e3 * (p_grasp_part[:3] - part_rest[:3]), 2).tolist(),
                          tail_x_mm=round(tail_x_mm(p_grasp_part), 2))
# ---- C. pivot path: fixture follows the wrist derived from each commanded part pose; fingers hold closed
rest_R = Rot_rest
Rend = Rot.from_quat(np.r_[rest_end[4:7], rest_end[3]])
slerp = Slerp([0.0, 1.0], Rot.concatenate([rest_R, Rend]))
path = [(np.asarray(s['origin_mm'], float) * 1e-3 - centre, slerp(float(s['t']))) for s in pc['steps']]
prev = h_grasp
fail = None
assert pc.get('path_complete'), 'pivot path for this candidate is not complete (stopped at %s)' % pc.get('stopped_at')
for i, (p_k, R_k) in enumerate(path):
    wk = wrist_for(p_k, R_k)
    drive(a.step_s, lerp(prev, wk), lambda f: cl)
    prev = wk
    qp = part_now()
    # EVALUATOR ABORT: the run stops when the sim part leaves the commanded pose by more than 20 mm (a gate on sim truth,
    # not a policy input)
    err = 1e3 * float(np.linalg.norm(qp[:3] - p_k))
    rec = dict(k=i, t=round(float(pc['steps'][i]['t']), 3), origin_err_mm=round(err, 2),
               tail_x_mm=round(tail_x_mm(qp), 2), normal_N=contact_normals())
    log['steps'].append(rec)
    if err > 20.0:
        fail = dict(step=i, reason='part did not follow the fixture, origin error %.1f mm' % err)
        break
log['path_failure'] = fail
if fail is None:
    log['max_origin_err_mm'] = round(max(s_['origin_err_mm'] for s_ in log['steps']), 2)
    # ---- D. open over 1.0 s, hold, retract 0.12 m along -x (fingers open)
    p_end_part = part_now().copy()
    h_end = prev.copy()                                   # release at the commanded wrist (no sim-state read)
    drive(1.0, lambda f: h_end, lambda f: cl + f * (op - cl))
    drive(0.5, lambda f: h_end, lambda f: op)
    log['after_open'] = dict(part_origin_mm=np.round(1e3 * (part_now()[:3] - p_end_part[:3]), 2).tolist(),
                             tail_x_mm=round(tail_x_mm(part_now()), 2), normal_N=contact_normals())
    h_ret = h_end.copy(); h_ret[0] -= 0.12
    drive(1.0, lerp(h_end, h_ret), lambda f: op)
    # ---- E. grasp push: re-approach the final part pose (fingers open), close, push +x until trailing end +6 mm
    # PERCEPTION STAND-IN: the re-grasp pose and the travel below read the measured part pose (sim state). A real policy
    # would need a pose estimate here; the measurement is used only to stand in for it.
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
    # release after the push: open, retract, clear the hand, then score with the hand away from the part
    drive(1.0, lambda f: h_last, lambda f: cl + f * (op - cl))
    drive(0.5, lambda f: h_last, lambda f: op)
    h_out = h_last.copy(); h_out[0] -= 0.12                # out of the mouth (-x), as the approach came in
    drive(1.0, lerp(h_last, h_out), lambda f: op)
    drive(1.0, lambda f: h_out, lambda f: op)
    log['final_tail_x_mm'] = round(tail_x_mm(part_now()), 2)
    log['robot_touching_final'] = hand_touch_part()

# ---- F. evaluator truth: place_eval on world poses (bench pos + centre)
world_q = np.asarray(hist_q, float).copy()
world_q[:, :3] += centre
if fail is None and hist_t[-1] - hist_t[0] >= 0.5:
    scene_slot = json.loads((ROOT / 'scene.json').read_text())['racks'][1]['slots']
    slot = next(s_ for s_ in scene_slot if s_['id'] == 'D01')
    log['place_eval'] = place_eval.score(b.verts, np.asarray(hist_t), world_q, slot, slots=scene_slot,
                                         robot_touching=hand_touch_part(), warnings=0)
else:
    log['place_eval'] = 'not scored: path failed'
log['warnings'] = int(sum(d.warning[i].number for i in range(len(d.warning))))
log['sim_time_s'] = round(t_clock, 2)
out = a.out
out.mkdir(parents=True)
(out / (a.label + '.json')).write_text(json.dumps(log, indent=1, default=float))
print(json.dumps({k: log.get(k) for k in ('after_close', 'path_failure', 'max_origin_err_mm', 'finish_push', 'place_eval')}, default=float)[:2500], flush=True)
