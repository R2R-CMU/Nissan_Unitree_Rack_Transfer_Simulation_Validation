"""Robot-free physics de-risk: can a two-pad tail pinch hold and steer part1 about the lip?

Two kinematic (mocap) pads (thumb, middle) sit at the contact points of a pinch candidate (part frame, from the
pinch JSON bank). The pads are squeezed 1.5 mm into the part, then their commanded positions follow the lip-supported
pivot path (pivot JSON, per-step origin and slerped orientation applied to the pad offsets, not to the part). After
the path the pads open 30 mm, a probe (fingertip stand-in, 12 mm sphere) pushes the trailing end along the part's long
axis to +6 mm, and place_eval scores the free-joint history (evaluator only). The finish-push probe start and travel use
the measured part pose from the sim: this is an ESTIMATE STAND-IN for a fingertip that would read a pose estimate, not
a policy input.

Pad forces are normal contact forces summed over pad-to-part contacts. No joint torque is computed.
Pads and probe are contype 2 mocap bodies, the same convention as probe_push_physics.py. Nothing is welded and no
friction is changed (pad friction .65 as in the probe template). Output: a new directory, one JSON file.

Usage: python -B tools/insert_study/pinch_physics_trial.py --pinch P.json --pivot V.json --out NEWDIR --label NAME
"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
import xml.etree.ElementTree as ET
from scipy.spatial.transform import Rotation as Rot, Slerp

ap = argparse.ArgumentParser()
ap.add_argument('--pinch', type=Path, required=True)
ap.add_argument('--pivot', type=Path, required=True)
ap.add_argument('--candidate', default='part1-tail-5-44-1')
ap.add_argument('--harness', default='/home/r2r/nissan-dev-Dvv5A9WN')
ap.add_argument('--release-json', type=Path, default=Path('/home/r2r/nissan-dec-wt-insert-plan/validation/insert_tail_study/release_map_rest_poses.json'))
ap.add_argument('--out', type=Path, required=True)
ap.add_argument('--label', required=True)
ap.add_argument('--press-mm', type=float, default=1.5)
ap.add_argument('--step-s', type=float, default=0.1)
ap.add_argument('--open-mm', type=float, default=30.0)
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
from trimstack.grasp_pinch import tail_bench
from trimstack import place_eval

pinch = json.loads(a.pinch.read_text())
cand = next(c for c in pinch['candidates'] if c['id'] == a.candidate)
piv = json.loads(a.pivot.read_text())
pc = next(c for c in piv['candidates'] if c['id'] == a.candidate)
rest0 = np.asarray(pinch['rest_world_m_wxyz'], float)
centre = np.asarray(pinch['slot_centre_m'], float)
rel = json.loads(a.release_json.read_text())
rest_end = next(r['final_pose_m_wxyz'] for c in rel['cases'] if c['trailing_end_x_mm'] == -20.0 for r in c['runs'][:1])
rest_end = np.asarray(rest_end, float)

# grasp bench at the -90 rest (same as the pinch search); wrist pose from T_wrist_part = inv(Tq(h)) @ b.T
from scipy.spatial.transform import Rotation as _R
from trimstack.grasp_pinch import _screen, TAIL_APPROACHES
from trimstack.grasp_bench import NAMES
bench = tail_bench(ROOT, 'part1', rest0, centre)
Tw = np.asarray(cand['T_wrist_part'], float)
Th = bench.T @ np.linalg.inv(Tw)
h_b = np.r_[Th[:3, 3], np.roll(_R.from_matrix(Th[:3, :3]).as_quat(), 1)]
op = np.array([cand['open'][k] for k in NAMES])
cl = np.array([cand['close'][k] for k in NAMES])
res = _screen(bench, h_b, op, cl, approach=tuple(cand['approach_clear']), offsets=(0.03, 0.06, 0.09, 0.12))
assert not isinstance(res, str), 'screen failed: %s' % res
_, touched = res
inv_bT = np.linalg.inv(bench.T)
PADS = {'thumb': 2, 'middle': 4}
rad, pad_part = {}, {}
for k, j in PADS.items():
    g = int(bench.curr[j - 2])
    rad[k] = float(bench.m.geom_size[g][0])
    t_close, pos_b, nrm_b = touched[j]
    pt = (inv_bT @ np.r_[pos_b, 1.0])[:3]
    n = inv_bT[:3, :3] @ np.asarray(nrm_b, float)
    n = n / np.linalg.norm(n)                              # points pad -> part (screen convention)
    pad_part[k] = dict(centre=pt - n * (rad[k] - a.press_mm * 1e-3), n=n, r=rad[k], closure=float(t_close), pt=pt)

# ---- model: settle-study rack D01 and part1 plus two pads and a probe (mocap, contype 2)
scene = S.manifest()
dest = scene['racks'][1]
idx = [s['id'] for s in dest['slots']].index('D01')
slot = dest['slots'][idx]
part = next(p for p in scene['parts'] if p['id'] == 'part1')
p_ = dict(part, id='scanned')
root = ET.Element('mujoco', model='pinch physics trial')
ET.SubElement(root, 'option', timestep='.001', integrator='implicitfast', solver='Newton', iterations='50',
              cone='elliptic', impratio='50', gravity='0 0 -9.81')
ET.SubElement(root, 'asset')
w = ET.SubElement(root, 'worldbody')
add_rack(w, dest)
a_el = root.find('asset')
for suffix, path in [('_skin', p_['visual'])] + [('_h%d' % j, h) for j, h in enumerate(p_['collision'])]:
    ET.SubElement(a_el, 'mesh', name='scanned' + suffix, file=str(TRIM_ROOT / path), inertia='shell')
add_trim(w, {'pos': [0, 0, 0], 'quat': [1, 0, 0, 0]}, p_, 'scanned')
for k in PADS:
    pb = ET.SubElement(w, 'body', name='pad_' + k, mocap='true', pos='0 0 0')
    ET.SubElement(pb, 'geom', name='pad_' + k + '_g', type='sphere', size=str(rad[k]), contype='2', conaffinity='2',
                  friction='.65 .002 .0001', rgba='1 0 0 1', density='0')
pr = ET.SubElement(w, 'body', name='probe', mocap='true', pos='0 0 0')
ET.SubElement(pr, 'geom', name='probe_g', type='sphere', size='0.012', contype='2', conaffinity='2',
              friction='.65 .002 .0001', rgba='0 1 0 1', density='0')
model = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
S.set_profile(model, 'stick')
bid = model.body('scanned').id
mocap = {k: model.body('pad_' + k).mocapid[0] for k in PADS}
mocap['probe'] = model.body('probe').mocapid[0]
v = S.body_cloud(model, bid)                              # body-frame CAD collision vertices
part_geoms = set(int(g) for g in np.where(model.geom_bodyid == bid)[0])
pad_geom = {k: model.geom('pad_' + k + '_g').id for k in PADS}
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

def pad_centres(p_k, R_k):
    return {k: p_k + R_k @ pad_part[k]['centre'] for k in PADS}

HIST_T, HIST_Q = [], []

def steps(sec):
    for _ in range(int(round(sec / dt))):
        mj.mj_step(model, d)
        if len(HIST_T) == 0 or d.time - HIST_T[-1] >= 0.01 - 1e-9:
            HIST_T.append(float(d.time))
            HIST_Q.append(d.qpos[:7].copy())

log = dict(label=a.label, candidate=a.candidate, press_mm=a.press_mm, pad_radius_mm={k: round(1e3 * r, 2) for k, r in rad.items()},
           pad_closure={k: pad_part[k]['closure'] for k in PADS}, steps=[])

# ---- 0. place part at -90 rest and pads at their squeezed centres; settle 0.5 s
d.qpos[:7] = rest0
mj.mj_forward(model, d)
R0 = R_of(rest0)
for k, c in pad_centres(rest0[:3], R0).items():
    d.mocap_pos[mocap[k]] = c
steps(0.5)
log['after_squeeze'] = dict(normal_N=normal_forces(), tail_x_mm=round(tail_x_mm(d.qpos), 2),
                            origin_drift_mm=round(1e3 * float(np.linalg.norm(d.qpos[:3] - rest0[:3])), 2))

# ---- 1. pivot path: pads follow the commanded part pose (origin from the pivot JSON, slerped orientation)
Rot0 = Rot.from_quat(np.r_[rest0[4:7], rest0[3]])
Rend = Rot.from_quat(np.r_[rest_end[4:7], rest_end[3]])
slerp = Slerp([0.0, 1.0], Rot.concatenate([Rot0, Rend]))
path = [(np.asarray(s['origin_mm'], float) * 1e-3, slerp(float(s['t'])).as_matrix()) for s in pc['steps']]
log['path_steps'] = len(path)
fail = None
for i, (p_k, R_k) in enumerate(path):
    for k, c in pad_centres(p_k, R_k).items():
        d.mocap_pos[mocap[k]] = c
    steps(a.step_s)
    err = 1e3 * float(np.linalg.norm(d.qpos[:3] - p_k))
    rec = dict(k=i, t=round(float(pc['steps'][i]['t']), 3), cmd_origin_mm=np.round(1e3 * p_k, 2).tolist(),
               act_origin_mm=np.round(1e3 * d.qpos[:3], 2).tolist(), origin_err_mm=round(err, 2),
               act_tail_x_mm=round(tail_x_mm(d.qpos), 2), normal_N=normal_forces())
    log['steps'].append(rec)
    if err > 20.0:
        fail = dict(step=i, reason='part did not follow the pads, origin error %.1f mm' % err)
        break
log['path_failure'] = fail

# ---- 2. release: pads move away from the part by open_mm, then settle
if fail is None:
    p_k, R_k = path[-1]
    base = pad_centres(p_k, R_k)
    nrm = {k: R_k @ (-pad_part[k]['n']) for k in PADS}
    for j in range(10):
        f = (j + 1) / 10
        for k in PADS:
            d.mocap_pos[mocap[k]] = base[k] + nrm[k] * f * a.open_mm * 1e-3
        steps(0.1)
    steps(1.5)
    log['after_release'] = dict(tail_x_mm=round(tail_x_mm(d.qpos), 2), origin_mm=np.round(1e3 * d.qpos[:3], 2).tolist(),
                                zmin_mm=round(1e3 * float((v @ R_of(d.qpos).T + d.qpos[:3])[:, 2].min()) , 2))
    # ---- 3. finish push: probe 2 mm behind the trailing-end face, moved along the part's long axis
    # ESTIMATE STAND-IN: the probe start and travel use the measured sim pose (d.qpos), not a pose estimate.
    q_m = d.qpos.copy()
    Rq = R_of(q_m)
    d_axis = Rq @ np.array([1., 0., 0.])
    com_y = float(part['com_m'][1])
    xmin = v[:, 0].min()
    face = v[v[:, 0] <= xmin + 0.005]
    pt_b = face[np.argmin(np.abs(face[:, 1] - com_y))]
    p_face = q_m[:3] + Rq @ pt_b
    c0 = p_face - (0.012 + 0.002) * d_axis
    target = a.push_to_mm * 1e-3
    s_need = max(0.0, (target - tail_x_mm(q_m) * 1e-3) / max(d_axis[0], 1e-6))
    d.mocap_pos[mocap['probe']] = c0
    steps(0.2)
    T = s_need / (a.push_speed_mm_s * 1e-3)
    n_p = max(1, int(round(T / dt)))
    for k in range(n_p):
        d.mocap_pos[mocap['probe']] = c0 + d_axis * (s_need * (k + 1) / n_p)
        mj.mj_step(model, d)
    # retract the probe 50 mm before the final settle so it is not pressing the part when scored
    d.mocap_pos[mocap['probe']] = c0 + d_axis * (s_need - 0.05)
    steps(1.5)
    log['finish_push'] = dict(travel_axis_mm=round(1e3 * s_need, 2), time_s=round(T, 2),
                              tail_x_after_mm=round(tail_x_mm(d.qpos), 2), origin_mm=np.round(1e3 * d.qpos[:3], 2).tolist())

# ---- 4. evaluator score (truth): place_eval on the free-joint history (evaluator only)
log['final_tail_x_mm'] = round(tail_x_mm(d.qpos), 2)
if fail is None and len(HIST_T) >= 2 and HIST_T[-1] - HIST_T[0] >= 0.5:
    log['place_eval'] = place_eval.score(v, np.asarray(HIST_T), np.asarray(HIST_Q), slot, slots=dest['slots'],
                                         robot_touching=False, warnings=int(sum(d.warning[i].number for i in range(len(d.warning)))))
else:
    log['place_eval'] = 'not scored: path failed or history under 0.5 s'
log['final_pose'] = d.qpos[:7].tolist()
log['warnings'] = int(sum(d.warning[i].number for i in range(len(d.warning))))
log['sim_time_s'] = round(float(d.time), 2)
out = a.out
out.mkdir(parents=True)
(out / (a.label + '.json')).write_text(json.dumps(log, indent=1, default=float))
print(json.dumps({k: log.get(k) for k in ('after_squeeze', 'path_failure', 'after_release', 'finish_push', 'final_tail_x_mm')}, default=float)[:1500], flush=True)
print('wrote', out / (a.label + '.json'), flush=True)
