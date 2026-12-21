"""Opposed-grip close study on the Bench (released Dex3 MJCF, rack D01 scene, part1 at the -90 tail-down rest).

Question: does a candidate close into an opposed grip (thumb AND an opposing finger each >= 3 N after the close, part moved
< 3 mm), and which digit lands first? Per-step log of digit normal forces (sim truth, evaluation only), first-touch times,
and part displacement from the rest pose.

Variants (--variant), all using the candidate's open/close finger targets:
  sim        all digits close together over --close-s (the pinch JSON targets).
  opp_first  the non-thumb (opposing) digits close over the first half, the thumb over the second half.
  thumb_first the thumb closes over the first half, the non-thumb digits over the second half.
  small_gap  all digits close together from a pre-shape halfway between open and close (--gap-frac of the way open).

--roll-sweep (step 2, run after a close): hold the part at the rest origin and command the wrist roll in steps of
--roll-step-deg up to +--roll-amp-deg and back to 0, then down to -amp and back. Logs commanded and achieved roll (XYZ
intrinsic, absolute, the same convention as the pinch JSON rest) per step; the ratio is the grip's roll authority.

Usage: python -B tools/insert_study/close_study.py --pinch P.json --candidate ID --variant NAME --out NEWDIR --label NAME
       [--close-s 1.0] [--hold-s 1.0] [--gap-frac 0.5] [--roll-sweep]
"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot

ap = argparse.ArgumentParser()
ap.add_argument('--pinch', type=Path, required=True)
ap.add_argument('--candidate', required=True)
ap.add_argument('--variant', default='sim', choices=['sim', 'opp_first', 'thumb_first', 'small_gap'])
ap.add_argument('--out', type=Path, required=True)
ap.add_argument('--label', required=True)
ap.add_argument('--close-s', type=float, default=1.0)
ap.add_argument('--hold-s', type=float, default=1.0)
ap.add_argument('--gap-frac', type=float, default=0.5)
ap.add_argument('--roll-sweep', action='store_true')
ap.add_argument('--roll-step-deg', type=float, default=2.5)
ap.add_argument('--roll-amp-deg', type=float, default=10.0)
ap.add_argument('--roll-hold-s', type=float, default=0.5)
ap.add_argument('--roll-axis', default='world_x', choices=['world_x', 'lip'], help='world_x: roll about world x (first XYZ angle); lip: 0 to -20 deg about the lip pivot axis through the rack contact point at rest')
ap.add_argument('--diagnose', action='store_true', help='per-step fixture torque/force saturation, hand roll, rack and pad contacts (evaluation only)')
ap.add_argument('--lift-mm', type=float, default=0.0, help='after the close, lift the grasp this far (fixture motion), hold, then sweep: the discriminator')
ap.add_argument('--seed', type=int, default=None, help='perturb the part rest: +-1 mm in x and y, +-1 deg roll')
ap.add_argument('--standoff', type=float, default=0.12, help='approach start: wrist this far back along -x (m)')
ap.add_argument('--open-extra', type=float, default=0.0, help='open the digits this fraction of the close-open travel beyond the candidate open pose (joint limits respected)')
a = ap.parse_args()
if a.lift_mm and not a.roll_sweep:
    ap.error('--lift-mm needs --roll-sweep')
if a.out.exists():
    sys.exit('choose a new output directory')
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
from grip_schedule import open_pose, close_pose
from trimstack.grasp_bench import Bench, NAMES, Tq
from trimstack.job import ROOT

pinch = json.loads(a.pinch.read_text())
cand = next(c for c in pinch['candidates'] if c['id'] == a.candidate)
rest0 = np.asarray(pinch['rest_world_m_wxyz'], float)
centre = np.asarray(pinch['slot_centre_m'], float)
Twp = np.asarray(cand['T_wrist_part'], float)
op = np.array([cand['open'][k] for k in NAMES])
cl = np.array([cand['close'][k] for k in NAMES])
_op_raw = op.copy()
screen = json.loads((a.pinch.parent / 'pinch_rack_screen.json').read_text())
digits = cand.get('digits') or cand.get('contact_digits') or next(c for c in screen['candidates'] if c['id'] == a.candidate)['digits']
thumb_idx = [0, 1, 2]                                  # right_hand_thumb_0..2
non_thumb = [j for j in range(7) if j not in thumb_idx]
opp_j = non_thumb

b = Bench(ROOT, 'part1', spec={'source_slot': 'D01', 'rack_index': 1, 'quat_wxyz': rest0[3:7].tolist(), 'rack_full': True})
m, d = b.m, b.d
if a.open_extra:
    _lo = np.array([m.jnt_range[m.joint(k).id][0] for k in NAMES]); _hi = np.array([m.jnt_range[m.joint(k).id][1] for k in NAMES])
    op = open_pose(_op_raw, cl, a.open_extra, _lo, _hi)
DT = m.opt.timestep
part_rest = np.r_[rest0[:3] - centre, rest0[3:7]]
if a.seed is not None:
    _rng = np.random.default_rng(a.seed)
    part_rest[:2] += _rng.uniform(-1e-3, 1e-3, 2)
    _dang = _rng.uniform(-np.deg2rad(1), np.deg2rad(1))
    _q = Rot.from_rotvec([_dang, 0.0, 0.0]) * Rot.from_quat(np.r_[part_rest[4:7], part_rest[3]])
    part_rest[3:7] = np.r_[_q.as_quat()[3], _q.as_quat()[:3]]          # xyzw -> wxyz
d.qpos[-7:] = part_rest
d.qvel[:] = 0.0
b.T = Tq(d.qpos[-7:])
mj.mj_forward(m, d)
Rot_rest = Rot.from_quat(np.r_[part_rest[4:7], part_rest[3]])
rpy0 = Rot_rest.as_euler('XYZ', degrees=True)


def wrist_for(p_bench, R):
    T = np.eye(4); T[:3, :3] = R.as_matrix(); T[:3, 3] = p_bench
    W = T @ np.linalg.inv(Twp)
    return np.r_[W[:3, 3], Rot.from_matrix(W[:3, :3]).as_quat()[[3, 0, 1, 2]]]


h_grasp = wrist_for(part_rest[:3], Rot_rest)
h_pre = h_grasp.copy(); h_pre[0] -= a.standoff
d.qpos[:7] = h_pre
d.qpos[b.qi] = op
mj.mj_forward(m, d)

hist = []           # per-step rows
t_clock = 0.0
NAMES_PAD = ['thumb', 'index', 'middle']
part_g = set(np.where(b.groups == 5)[0].tolist())


def digit_of_geom(g):
    bname = mj.mj_id2name(m, mj.mjtObj.mjOBJ_BODY, int(m.geom_bodyid[g])) or ''
    for k in NAMES_PAD:
        if k in bname:
            return k
    return None


DIG_OF = {g: digit_of_geom(g) for g in range(m.ngeom)}


def contacts_by_digit():
    """Normal force per digit: pad spheres (out) and any link of the digit's chain (link)."""
    out = {k: 0.0 for k in NAMES_PAD}
    link = {k: 0.0 for k in NAMES_PAD}
    pad = {int(g): NAMES_PAD[i] for i, g in enumerate(b.curr)}
    f6 = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        for g_hand, g_other in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
            if g_other not in part_g:
                continue
            if g_hand in pad:
                mj.mj_contactForce(m, d, i, f6)
                out[pad[g_hand]] += abs(float(f6[0]))
            if DIG_OF.get(g_hand) is not None:
                mj.mj_contactForce(m, d, i, f6)
                link[DIG_OF[g_hand]] += abs(float(f6[0]))
    return {k: round(v, 3) for k, v in out.items()}, {k: round(v, 3) for k, v in link.items()}


def part_roll_deg():
    qp = d.qpos[-7:]
    return float(Rot.from_quat(np.r_[qp[4:7], qp[3]]).as_euler('XYZ', degrees=True)[0])


rack_g = set(np.where(b.groups == 0)[0].tolist())
pad_geom_name = {int(g): NAMES_PAD[i] for i, g in enumerate(b.curr)}
_hand0 = {}


def fixture_demand(p):
    """Fixture demand before the step: force and torque commands (N, N m) and whether the clip is active."""
    dv = np.empty(3)
    mj.mju_subQuat(dv, p[3:], d.qpos[3:7])
    tq = 75 * dv - 0.4 * d.qvel[3:6]
    fo = 18000 * (p[:3] - d.qpos[:3]) - 105 * d.qvel[:3] + np.array([0, 0, 9.81 * b.mass])
    return dict(torque_demand_Nm=[round(float(v), 3) for v in tq], torque_sat=bool(np.any(np.abs(tq) > 5)),
                force_demand_N=[round(float(v), 2) for v in fo], force_sat=bool(np.any(np.abs(fo) > 90)))


def contact_diag():
    """Rack-part normal force and centroid; pad-part centroids by digit (sim frame = bench frame)."""
    f6 = np.zeros(6)
    rack_F, rack_c = 0.0, np.zeros(3)
    pad_F, pad_c = {k: 0.0 for k in NAMES_PAD}, {k: np.zeros(3) for k in NAMES_PAD}
    for i in range(d.ncon):
        c = d.contact[i]
        for g_h, g_o in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
            if g_o not in part_g:
                continue
            if g_h in rack_g:
                mj.mj_contactForce(m, d, i, f6)
                rack_F += abs(float(f6[0])); rack_c += abs(float(f6[0])) * c.pos
            if g_h in pad_geom_name:
                mj.mj_contactForce(m, d, i, f6)
                pad_F[pad_geom_name[g_h]] += abs(float(f6[0])); pad_c[pad_geom_name[g_h]] += abs(float(f6[0])) * c.pos
    pc = part_now_pos = d.qpos[-7:-4]
    out = dict(rack_N=round(rack_F, 3),
               rack_centroid_mm=(1e3 * rack_c / rack_F).round(2).tolist() if rack_F > 1e-9 else None,
               rack_side_y=(None if rack_F < 1e-9 else ('+y' if rack_c[1] / rack_F > pc[1] else '-y')))
    for k in NAMES_PAD:
        out['pad_%s_centroid_mm' % k] = (1e3 * pad_c[k] / pad_F[k]).round(2).tolist() if pad_F[k] > 1e-9 else None
    return out


def hand_roll_deg(qw):
    return float(Rot.from_quat(np.r_[qw[1:4], qw[0]]).as_euler('XYZ', degrees=True)[0])


_sat = dict(t=False, f=False, tmax=0.0, fmax=0.0)


def fixture(p, q, phase, extra=None):
    global t_clock
    pre = fixture_demand(p) if a.diagnose else None
    if pre is not None:       # per-step clip bookkeeping (every step, not only logged rows)
        _sat['t'] |= pre['torque_sat']; _sat['f'] |= pre['force_sat']
        _sat['tmax'] = max(_sat['tmax'], max(abs(v) for v in pre['torque_demand_Nm']))
        _sat['fmax'] = max(_sat['fmax'], max(abs(v) for v in pre['force_demand_N']))
    b.step(p, q)
    t_clock += DT
    if not hist or t_clock - hist[-1]['t'] >= 0.01 - 1e-9:
        qp = d.qpos[-7:]
        pad_N, link_N = contacts_by_digit()
        row = dict(t=round(t_clock, 3), phase=phase, normal_N=pad_N, link_N=link_N,
                   disp_mm=round(1e3 * float(np.linalg.norm(qp[:3] - part_rest[:3])), 3),
                   roll_deg=round(part_roll_deg(), 3))
        if a.diagnose:
            row.update(pre)
            row.update(dict(steps_since_row_torque_sat=_sat['t'], steps_since_row_force_sat=_sat['f'],
                            steps_since_row_max_torque_demand_Nm=round(_sat['tmax'], 3),
                            steps_since_row_max_force_demand_N=round(_sat['fmax'], 2)))
            _sat.update(t=False, f=False, tmax=0.0, fmax=0.0)
            row.update(contact_diag())
            row['hand_roll_deg'] = round(hand_roll_deg(d.qpos[3:7]), 3)
            row['cmd_hand_roll_deg'] = round(hand_roll_deg(p[3:7]), 3)
            row['hand_pos_mm'] = (1e3 * d.qpos[:3]).round(2).tolist()
        if extra:
            row.update(extra)
        hist.append(row)


def drive(seconds, p_fn, q_fn, phase):
    n = max(1, int(round(seconds / DT)))
    for k in range(n):
        f = (k + 1) / n
        fixture(p_fn(f), q_fn(f), phase)


def joint_schedule(f, lo_j, hi_j, s, e):
    """Per-joint closing fraction for a window [s, e] of the closing phase (linear)."""
    g = np.clip((f - s) / max(e - s, 1e-9), 0.0, 1.0)
    return g


def close_q(f):
    q = np.zeros(7)
    if a.variant == 'sim':
        return op + f * (cl - op)
    if a.variant == 'small_gap':
        o2 = cl + (op - cl) * a.gap_frac
        return o2 + f * (cl - o2)
    if a.variant == 'opp_first':
        return close_pose(f, 'opp_first', op, cl)
    elif a.variant == 'thumb_first':
        win = {j: (0.0, 0.5) for j in thumb_idx}
        win.update({j: (0.5, 1.0) for j in opp_j})
    for j in range(7):
        s, e = win[j]
        g = joint_schedule(f, None, None, s, e)
        q[j] = op[j] + g * (cl[j] - op[j])
    return q


def lerp(a0, a1):
    """Wrist pose interpolation: linear position, sign-aligned and renormalised quaternion (wxyz)."""
    if np.dot(a0[3:], a1[3:]) < 0:
        a1 = a1.copy(); a1[3:] *= -1.0
    def f_(f):
        v_ = a0 + (a1 - a0) * f
        v_[3:] /= np.linalg.norm(v_[3:])
        return v_
    return f_


# ---- approach (fingers open), 1.0 s
drive(1.0, lambda f: h_pre + (h_grasp - h_pre) * f, lambda f: op, 'approach')
if a.variant == 'small_gap':
    open_start = cl + (op - cl) * a.gap_frac
    drive(0.3, lambda f: h_grasp, lambda f: op + f * (open_start - op), 'pre_shape')
# ---- close
drive(a.close_s, lambda f: h_grasp, close_q, 'close')
# ---- hold
drive(a.hold_s, lambda f: h_grasp, lambda f: cl, 'hold')

last = hist[-1]
first_touch = {}
first_touch_link = {}
for r in hist:
    for k, v in r['normal_N'].items():
        if v > 0.05 and k not in first_touch:
            first_touch[k] = r['t']
    for k, v in r['link_N'].items():
        if v > 0.05 and k not in first_touch_link:
            first_touch_link[k] = r['t']
opp_name = [k for k in digits if k != 'thumb'][0]
gate = dict(thumb_N=last['normal_N']['thumb'], opp_N=last['normal_N'][opp_name], opp_digit=opp_name,
            part_disp_mm=last['disp_mm'], pass_gate=bool(last['normal_N']['thumb'] >= 3.0 and last['normal_N'][opp_name] >= 3.0
                                                       and last['disp_mm'] < 3.0))
result = dict(label=a.label, candidate=a.candidate, variant=a.variant, digits=digits, gap_frac=a.gap_frac, seed=a.seed, lift_mm=a.lift_mm, diagnose=a.diagnose, roll_axis=a.roll_axis,
              standoff_m=a.standoff, open_extra=a.open_extra, open_used_rad=[round(float(v), 4) for v in op],
              first_touch_s=first_touch, first_touch_link_s=first_touch_link, gate=gate)

# ---- roll sweep (step 2): hold the part at the rest origin, command wrist roll (absolute XYZ roll, deg)
if a.roll_sweep and a.roll_axis == 'lip':
    # lip-pivot sweep: rotate about LIP_AXIS through the rack contact centroid; --roll-step-deg/--roll-amp-deg are not used here
    LIP_AXIS = np.array([-0.737, 0.673, 0.058]); LIP_AXIS = LIP_AXIS / np.linalg.norm(LIP_AXIS)
    rc = contact_diag()['rack_centroid_mm']
    if rc is None:
        raise SystemExit('lip roll: no rack contact at rest; cannot place pivot (no result written)')
    P_lip = np.asarray(rc, float) * 1e-3          # lip contact point, rack contact centroid at rest
    result['lip_pivot_m'] = [round(float(v), 5) for v in P_lip]
    result['lip_axis'] = [round(float(v), 5) for v in LIP_AXIS]
    if a.lift_mm:
        h_lift = wrist_for(part_rest[:3] + np.array([0.0, 0.0, a.lift_mm * 1e-3]), Rot_rest)
        drive(1.0, lerp(h_grasp, h_lift), lambda f: cl, 'lift')
        drive(1.0, lambda f: h_lift, lambda f: cl, 'lift_hold')
    p_start = d.qpos[-7:-4].copy()
    R_part0 = Rot.from_quat(np.r_[d.qpos[-3:], d.qpos[-4]])
    R_hand0 = Rot.from_quat(np.r_[d.qpos[4:7], d.qpos[3]])
    result['lift_check'] = dict(lift_mm=a.lift_mm, **contact_diag())
    angles = list(np.arange(0.0, -20.001, -2.5)) + list(np.arange(-17.5, 0.001, 2.5))
    # current wrist command (the pose the hand is driven to now); rotating it rigidly about the pivot
    # makes the 0 deg step a hold rather than a jump by the close/lift slip
    h0 = h_lift if a.lift_mm else h_grasp
    h_prev = np.asarray(h0, float)
    sweep = []
    for th in angles:
        Rth = Rot.from_rotvec(LIP_AXIS * np.radians(th))
        p_cmd = P_lip + Rth.apply(p_start - P_lip)
        p_h = P_lip + Rth.apply(h0[:3] - P_lip)
        R_h = Rth * Rot.from_quat(h0[[4, 5, 6, 3]])
        h_cmd = np.r_[p_h, R_h.as_quat()[[3, 0, 1, 2]]]
        drive(1.0, lerp(h_prev, h_cmd), lambda f: cl, 'roll_ramp')
        drive(a.roll_hold_s, lambda f, hc=h_cmd: hc, lambda f: cl, 'roll')
        h_prev = h_cmd
        Rp = Rot.from_quat(np.r_[d.qpos[-3:], d.qpos[-4]]) * R_part0.inv()
        Rh = Rot.from_quat(np.r_[d.qpos[4:7], d.qpos[3]]) * R_hand0.inv()
        ang_part = float(np.degrees(np.dot((Rp).as_rotvec(), LIP_AXIS)))
        ang_hand = float(np.degrees(np.dot((Rh).as_rotvec(), LIP_AXIS)))
        nrm = contacts_by_digit()[0]
        sweep.append(dict(cmd_angle_deg=round(float(th), 3), part_angle_deg=round(ang_part, 3), hand_angle_deg=round(ang_hand, 3),
                          drift_mm=round(1e3 * float(np.linalg.norm(d.qpos[-7:-4] - p_start)), 3),
                          track_err_mm=round(1e3 * float(np.linalg.norm(d.qpos[-7:-4] - p_cmd)), 3),
                          normal_N=nrm, rack_diag=contact_diag()))
    cmd = np.array([x['cmd_angle_deg'] for x in sweep]); ach = np.array([x['part_angle_deg'] for x in sweep])
    slope = float(np.polyfit(cmd, ach, 1)[0]) if np.ptp(cmd) > 0 else None
    result['roll_sweep'] = dict(axis='lip', steps=sweep, slope_achieved_per_commanded=round(slope, 4) if slope is not None else None,
                                max_drift_mm=round(max(x['drift_mm'] for x in sweep), 3),
                                max_track_err_mm=round(max(x['track_err_mm'] for x in sweep), 3))
elif a.roll_sweep:
    def rpy_cmd(dr):
        rr = rpy0.copy(); rr[0] = rpy0[0] + dr
        return Rot.from_euler('XYZ', rr, degrees=True)
    sweep = []
    n_st = int(round(a.roll_amp_deg / a.roll_step_deg))
    seq = list(np.linspace(0, a.roll_amp_deg, n_st + 1)) + list(np.linspace(a.roll_amp_deg, -a.roll_amp_deg, 2 * n_st + 1))[1:] \
        + list(np.linspace(-a.roll_amp_deg, 0, n_st + 1))[1:]
    if a.lift_mm:
        h_lift = wrist_for(part_rest[:3] + np.array([0.0, 0.0, a.lift_mm * 1e-3]), Rot_rest)
        drive(1.0, lerp(h_grasp, h_lift), lambda f: cl, 'lift')
        drive(1.0, lambda f: h_lift, lambda f: cl, 'lift_hold')
    base_pos = part_rest[:3] + np.array([0.0, 0.0, a.lift_mm * 1e-3])
    roll_start = part_roll_deg()
    h_start_q = d.qpos[3:7].copy()
    pos_start = d.qpos[-7:-4].copy()
    result['lift_check'] = dict(lift_mm=a.lift_mm, **contact_diag())
    for dr in seq:
        R = rpy_cmd(float(dr))
        h_cmd = wrist_for(base_pos, R)
        drive(a.roll_hold_s, lambda f, hc=h_cmd: hc, lambda f: cl, 'roll')
        sweep.append(dict(cmd_roll_deg=round(float(dr), 3), achieved_roll_deg=round(part_roll_deg() - roll_start, 3),
                          disp_mm=round(1e3 * float(np.linalg.norm(d.qpos[-7:-4] - part_rest[:3])), 3),
                          drift_from_sweep_start_mm=round(1e3 * float(np.linalg.norm(d.qpos[-7:-4] - pos_start)), 3),
                          normal_N=contacts_by_digit()[0], hand_roll_rel_deg=round(hand_roll_deg(d.qpos[3:7]) - hand_roll_deg(h_start_q), 3),
                          rack_diag=contact_diag()))
    cmd = np.array([s['cmd_roll_deg'] for s in sweep]); ach = np.array([s['achieved_roll_deg'] for s in sweep])
    slope = float(np.polyfit(cmd, ach, 1)[0]) if np.ptp(cmd) > 0 else None
    result['roll_sweep'] = dict(steps=sweep, slope_achieved_per_commanded=round(slope, 4) if slope is not None else None,
                                max_achieved_deg=round(float(ach.max()), 3), min_achieved_deg=round(float(ach.min()), 3))

result['samples'] = hist
a.out.mkdir(parents=True, exist_ok=False)
(a.out / (a.label + '.json')).write_text(json.dumps(result, indent=1))
print(json.dumps(dict(label=a.label, gate=gate, first_touch_s=first_touch,
                      roll=result.get('roll_sweep', {}).get('slope_achieved_per_commanded'))), flush=True)
