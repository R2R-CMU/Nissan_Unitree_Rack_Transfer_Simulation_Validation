"""Robot-free force-limited pinch trial: can a two-pad tail pinch hold part1 through the lip-supported pivot path?

Replaces the penetration-driven pinch_physics_trial.py for the grip question (that script is kept, superseded).

Bound (per digit): the finger joint torque limits (actuator forcerange of the hand model, per joint) and the joint
axes/anchors at the pinch posture give the largest normal force on the contact point that keeps every joint of the digit
within its limit: F_max = min_j tau_j / |a_j . ((c - p_j) x n)|. Friction and tangential loads are not included.

Pads: each pad is a 0.05 kg body on a slide joint (axis = contact normal, part frame) under a mocap carrier that follows
the commanded pivot-path pose (origin and slerped orientation). A motor (gear 1) pushes the pad into the part with
ctrl = frac * F_max of its digit. The pads close by force, not by commanded penetration. Pad friction is read from the
hand model's fingertip geom. Pad damping 0.5 N s/m is a stand-in (not from the hand model). No weld, no friction change.
Release: the motor pulls the pad back to its -60 mm slide limit. Finish push: probe at the trailing end, moved along the
part's long axis to +6 mm; probe start and travel use the measured sim pose (ESTIMATE STAND-IN for a fingertip reading a
pose estimate; not a policy input). place_eval (evaluator truth) is called only when the path completes.

Usage: python -B tools/insert_study/pinch_force_trial.py --pinch P.json --pivot V.json --candidate ID --frac F --out NEWDIR --label NAME
"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
import xml.etree.ElementTree as ET
from scipy.spatial.transform import Rotation as Rot, Slerp

ap = argparse.ArgumentParser()
ap.add_argument('--pinch', type=Path, required=True)
ap.add_argument('--pivot', type=Path, required=True)
ap.add_argument('--candidate', required=True)
ap.add_argument('--frac', type=float, required=True)
ap.add_argument('--harness', default='/home/r2r/nissan-dev-Dvv5A9WN')
ap.add_argument('--release-json', type=Path, default=Path('/home/r2r/nissan-dec-wt-insert-plan/validation/insert_tail_study/release_map_rest_poses.json'))
ap.add_argument('--out', type=Path, required=True)
ap.add_argument('--label', required=True)
ap.add_argument('--step-s', type=float, default=0.1)
ap.add_argument('--pad-damping', type=float, default=0.5)
ap.add_argument('--push-to-mm', type=float, default=6.0)
ap.add_argument('--push-speed-mm-s', type=float, default=10.0)
a = ap.parse_args()
if a.out.exists():
    sys.exit('choose a new output directory')
sys.path.insert(0, a.harness)
sys.path.insert(0, '/home/r2r/nissan-dec-wt-insert-plan')
import settle_study as S
from build import ROOT as TRIM_ROOT, add_rack, add_trim
from trimstack.job import ROOT
from trimstack.grasp_pinch import tail_bench, _screen
from trimstack.grasp_bench import NAMES
from trimstack import place_eval

pinch = json.loads(a.pinch.read_text())
cand = next(c for c in pinch['candidates'] if c['id'] == a.candidate)
piv = json.loads(a.pivot.read_text())
pc = next(c for c in piv['candidates'] if c['id'] == a.candidate)
rest0 = np.asarray(pinch['rest_world_m_wxyz'], float)
centre = np.asarray(pinch['slot_centre_m'], float)
rel = json.loads(a.release_json.read_text())
rest_end = np.asarray(next(r['final_pose_m_wxyz'] for c in rel['cases'] if c['trailing_end_x_mm'] == -20.0 for r in c['runs'][:1]), float)

# ---- 1. bench: contacts at the screen (same as the pinch search), then the per-digit force bound
bench = tail_bench(ROOT, 'part1', rest0, centre)
Th = bench.T @ np.linalg.inv(np.asarray(cand['T_wrist_part'], float))
h_b = np.r_[Th[:3, 3], np.roll(Rot.from_matrix(Th[:3, :3]).as_quat(), 1)]
op = np.array([cand['open'][k] for k in NAMES])
cl = np.array([cand['close'][k] for k in NAMES])
res = _screen(bench, h_b, op, cl, approach=tuple(cand['approach_clear']), offsets=(0.03, 0.06, 0.09, 0.12))
assert not isinstance(res, str), 'screen failed: %s' % res
_, touched = res
inv_bT = np.linalg.inv(bench.T)
DIGITS = {'thumb': (2, NAMES[0:3]), 'middle': (4, NAMES[5:7])}

def joint_rows(t, c, n, joints):
    bench.update(h_b, op + t * (cl - op))
    rows = []
    for nm in joints:
        jid = bench.m.joint(nm).id
        anc = bench.d.xanchor[jid].copy()
        ax = bench.d.xaxis[jid].copy()
        r = abs(float(ax @ np.cross(c - anc, n)))
        tau = float(bench.m.jnt_actfrcrange[jid, 1])          # joint torque limit (N m), the arm limit in insert_plan
        assert tau > 0, 'no joint torque limit for %s' % nm
        rows.append(dict(joint=nm, moment_arm_mm=round(1e3 * r, 2), limit_Nm=round(tau, 3),
                         fmax_N=round(tau / r, 2) if r > 1e-7 else None))
    return rows

PADS = {}
bound = {}
for k, (j, joints) in DIGITS.items():
    t_c, pos_b, nrm_b = touched[j]
    c_b = np.asarray(pos_b, float)
    n_b = np.asarray(nrm_b, float) / np.linalg.norm(nrm_b)        # pad -> part (screen convention)
    rows = joint_rows(t_c, c_b, n_b, joints)
    finite = [r_['fmax_N'] for r_ in rows if r_['fmax_N'] is not None]
    fmax = float(min(finite))
    bound[k] = dict(closure=round(float(t_c), 3), joints=rows, fmax_N=round(fmax, 2))
    pt = (inv_bT @ np.r_[c_b, 1.0])[:3]
    n = inv_bT[:3, :3] @ n_b
    n = n / np.linalg.norm(n)
    g = int(bench.curr[j - 2])
    fr = bench.m.geom_friction[g].copy()
    PADS[k] = dict(pt=pt, n=n, r=float(bench.m.geom_size[g][0]), fric=fr, fmax=fmax, closure=float(t_c))

# ---- 2. model: rack D01, part1 (free), two force-driven pads on carriers, probe
scene = S.manifest()
dest = scene['racks'][1]
idx = [s['id'] for s in dest['slots']].index('D01')
slot = dest['slots'][idx]
part = next(p for p in scene['parts'] if p['id'] == 'part1')
p_ = dict(part, id='scanned')
root = ET.Element('mujoco', model='pinch force trial')
ET.SubElement(root, 'option', timestep='.001', integrator='implicitfast', solver='Newton', iterations='50',
              cone='elliptic', impratio='50', gravity='0 0 -9.81')
ET.SubElement(root, 'asset')
w = ET.SubElement(root, 'worldbody')
add_rack(w, dest)
a_el = root.find('asset')
for suffix, path in [('_skin', p_['visual'])] + [('_h%d' % j, h) for j, h in enumerate(p_['collision'])]:
    ET.SubElement(a_el, 'mesh', name='scanned' + suffix, file=str(TRIM_ROOT / path), inertia='shell')
add_trim(w, {'pos': [0, 0, 0], 'quat': [1, 0, 0, 0]}, p_, 'scanned')
act = ET.SubElement(root, 'actuator')
for k, P in PADS.items():
    car = ET.SubElement(w, 'body', name='car_' + k, mocap='true', pos='0 0 0')
    pad_b = ET.SubElement(car, 'body', name='pad_' + k, pos=' '.join(f'{x:.6f}' for x in (P['pt'] - P['n'] * P['r'])), gravcomp='1')
    ET.SubElement(pad_b, 'inertial', pos='0 0 0', mass='0.05', diaginertia='1e-5 1e-5 1e-5')
    ET.SubElement(pad_b, 'joint', name='slide_' + k, type='slide', axis=' '.join(f'{x:.6f}' for x in P['n']),
                  range='-0.06 0.02', damping=str(a.pad_damping))
    ET.SubElement(pad_b, 'geom', name='pad_' + k + '_g', type='sphere', size=f"{P['r']:.6f}", contype='2', conaffinity='2',
                  friction=' '.join(f'{x:.6f}' for x in P['fric']), rgba='1 0 0 1', density='0')
    ET.SubElement(act, 'motor', name='m_' + k, joint='slide_' + k, gear='1', ctrllimited='true',
                  ctrlrange=f"-{P['fmax']:.4f} {P['fmax']:.4f}")
pr = ET.SubElement(w, 'body', name='probe', mocap='true', pos='0 0 0')
ET.SubElement(pr, 'geom', name='probe_g', type='sphere', size='0.012', contype='2', conaffinity='2',
              friction='.65 .002 .0001', rgba='0 1 0 1', density='0')
model = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
S.set_profile(model, 'stick')
bid = model.body('scanned').id
car_id = {k: model.body('car_' + k).mocapid[0] for k in PADS}
probe_id = model.body('probe').mocapid[0]
v = S.body_cloud(model, bid)
part_geoms = set(int(g) for g in np.where(model.geom_bodyid == bid)[0])
pad_geom = {k: model.geom('pad_' + k + '_g').id for k in PADS}
slide = {k: model.joint('slide_' + k).id for k in PADS}
ctrl_id = {k: model.actuator('m_' + k).id for k in PADS}
dt = model.opt.timestep
d = mj.MjData(model)

def R_of(q):
    r = np.empty(9); mj.mju_quat2Mat(r, q[3:7]); return r.reshape(3, 3)

def tail_x_mm(q):
    return 1e3 * float((v @ R_of(q).T + q[:3])[:, 0].min())

def normal_forces():
    tot = {k: 0.0 for k in PADS}
    f6 = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        for k, pg in pad_geom.items():
            if (c.geom1 == pg and c.geom2 in part_geoms) or (c.geom2 == pg and c.geom1 in part_geoms):
                mj.mj_contactForce(model, d, i, f6)
                tot[k] += abs(float(f6[0]))
    return {k: round(x, 3) for k, x in tot.items()}

HIST_T, HIST_Q = [], []
def steps(sec):
    for _ in range(int(round(sec / dt))):
        mj.mj_step(model, d)
        if not HIST_T or d.time - HIST_T[-1] >= 0.01 - 1e-9:
            HIST_T.append(float(d.time)); HIST_Q.append(d.qpos[:7].copy())

def _tang(vec, n):
    return vec - (vec @ n) * n

def robot_touch_final():
    f = [int(model.geom('pad_' + k + '_g').id) for k in PADS] + [int(model.geom('probe_g').id)]
    for i in range(d.ncon):
        c = d.contact[i]
        if (c.geom1 in f and c.geom2 in part_geoms) or (c.geom2 in f and c.geom1 in part_geoms):
            return True
    return False

def set_carriers(p_k, R_k):
    q = Rot.from_matrix(R_k).as_quat()[[3, 0, 1, 2]]
    for k in PADS:
        d.mocap_pos[car_id[k]] = p_k
        d.mocap_quat[car_id[k]] = q

def set_ctrl(frac_or_val):
    for k in PADS:
        d.ctrl[ctrl_id[k]] = frac_or_val[k] if isinstance(frac_or_val, dict) else frac_or_val

def mk_squeeze():
    return {k: a.frac * PADS[k]['fmax'] for k in PADS}

log = dict(label=a.label, candidate=a.candidate, frac=a.frac, bound=bound, pad_friction=[round(float(x), 4) for x in
           next(iter(PADS.values()))['fric']], pad_radius_mm={k: round(1e3 * P['r'], 2) for k, P in PADS.items()},
           pad_force_cmd_N={k: round(v_, 3) for k, v_ in mk_squeeze().items()}, steps=[])

# ---- 3. squeeze by force at the -90 rest (carriers at the rest pose), settle 0.5 s
d.qpos[:7] = rest0
set_carriers(rest0[:3], R_of(rest0))
set_ctrl(mk_squeeze())
mj.mj_forward(model, d)
steps(0.5)
log['after_squeeze'] = dict(normal_N=normal_forces(), slide_mm={k: round(1e3 * float(d.qpos[model.jnt_qposadr[slide[k]]]), 3) for k in PADS},
                            tail_x_mm=round(tail_x_mm(d.qpos), 2), origin_drift_mm=round(1e3 * float(np.linalg.norm(d.qpos[:3] - rest0[:3])), 2))

# ---- 4. pivot path: carriers follow the commanded pose
Rot0 = Rot.from_quat(np.r_[rest0[4:7], rest0[3]])
Rend = Rot.from_quat(np.r_[rest_end[4:7], rest_end[3]])
slerp = Slerp([0.0, 1.0], Rot.concatenate([Rot0, Rend]))
path = [(np.asarray(s['origin_mm'], float) * 1e-3, slerp(float(s['t'])).as_matrix()) for s in pc['steps']]
ref = {}
for k in PADS:
    ref[k] = (R_of(d.qpos).T @ (d.xpos[model.body('pad_' + k).id] - d.qpos[:3]))   # pad centre, part frame, after squeeze
fail = None
for i, (p_k, R_k) in enumerate(path):
    set_carriers(p_k, R_k)
    steps(a.step_s)
    err = 1e3 * float(np.linalg.norm(d.qpos[:3] - p_k))
    Ra = R_of(d.qpos)
    slip = {k: round(1e3 * float(np.linalg.norm(_tang(Ra.T @ (d.xpos[model.body('pad_' + k).id] - d.qpos[:3]) - ref[k], PADS[k]['n']))), 2) for k in PADS}
    rec = dict(k=i, t=round(float(pc['steps'][i]['t']), 3), origin_err_mm=round(err, 2),
               act_tail_x_mm=round(tail_x_mm(d.qpos), 2), normal_N=normal_forces(), pad_slip_mm=slip,
               slide_mm={k: round(1e3 * float(d.qpos[model.jnt_qposadr[slide[k]]]), 3) for k in PADS})
    log['steps'].append(rec)
    if err > 20.0:
        fail = dict(step=i, reason='part did not follow the pads, origin error %.1f mm' % err)
        break
log['path_failure'] = fail
log['max_origin_err_mm'] = round(max(s_['origin_err_mm'] for s_ in log['steps']), 2)
log['max_pad_slip_mm'] = {k: round(max(s_['pad_slip_mm'][k] for s_ in log['steps']), 2) for k in PADS}

if fail is None:
    # ---- 5. release: motor pulls the pads back to the -60 mm slide limit; settle
    set_ctrl({k: -PADS[k]['fmax'] for k in PADS})
    steps(1.0)
    set_ctrl(0.0)
    steps(1.5)
    log['after_release'] = dict(tail_x_mm=round(tail_x_mm(d.qpos), 2), origin_mm=np.round(1e3 * d.qpos[:3], 2).tolist(),
                                pad_slide_mm={k: round(1e3 * float(d.qpos[model.jnt_qposadr[slide[k]]]), 2) for k in PADS},
                                normal_N=normal_forces())
    # ---- 6. finish push: ESTIMATE STAND-IN (probe start and travel use the measured sim pose d.qpos)
    q_m = d.qpos.copy(); Rq = R_of(q_m)
    d_axis = Rq @ np.array([1., 0., 0.])
    com_y = float(part['com_m'][1])
    xmin = v[:, 0].min()
    face = v[v[:, 0] <= xmin + 0.005]
    pt_b = face[np.argmin(np.abs(face[:, 1] - com_y))]
    p_face = q_m[:3] + Rq @ pt_b
    c0 = p_face - (0.012 + 0.002) * d_axis
    s_need = max(0.0, (a.push_to_mm * 1e-3 - tail_x_mm(q_m) * 1e-3) / max(d_axis[0], 1e-6))
    d.mocap_pos[probe_id] = c0
    steps(0.2)
    T = s_need / (a.push_speed_mm_s * 1e-3)
    n_p = max(1, int(round(T / dt)))
    for kk in range(n_p):
        d.mocap_pos[probe_id] = c0 + d_axis * (s_need * (kk + 1) / n_p)
        steps(dt)
    d.mocap_pos[probe_id] = c0 + d_axis * (s_need - 0.05)
    steps(1.5)
    log['finish_push'] = dict(travel_axis_mm=round(1e3 * s_need, 2), time_s=round(T, 2),
                              tail_x_after_mm=round(tail_x_mm(d.qpos), 2), origin_mm=np.round(1e3 * d.qpos[:3], 2).tolist())

log['final_tail_x_mm'] = round(tail_x_mm(d.qpos), 2)
log['robot_touching_final'] = robot_touch_final()
if fail is None and HIST_T[-1] - HIST_T[0] >= 0.5:
    log['place_eval'] = place_eval.score(v, np.asarray(HIST_T), np.asarray(HIST_Q), slot, slots=dest['slots'],
                                         robot_touching=robot_touch_final(), warnings=int(sum(d.warning[i].number for i in range(len(d.warning)))))
else:
    log['place_eval'] = 'not scored: path failed'
log['warnings'] = int(sum(d.warning[i].number for i in range(len(d.warning))))
out = a.out
out.mkdir(parents=True)
(out / (a.label + '.json')).write_text(json.dumps(log, indent=1, default=float))
print(json.dumps({k: log.get(k) for k in ('bound', 'after_squeeze', 'path_failure', 'max_origin_err_mm', 'max_pad_slip_mm', 'final_tail_x_mm', 'place_eval')}, default=float)[:2500], flush=True)
