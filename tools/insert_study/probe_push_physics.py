"""B physics trial (robot-free, fixed base): part1 released at the tail-down rest (trailing end -90 mm, roll 90, the
release-map stand-in pose), settle 1.0 s, then a kinematic probe (r = 12 mm sphere, a mocap body, the fingertip stand-in)
is driven along the part's inclined axis against the trailing end face (the face point nearest mid-height), commanded
positions only (no part trajectory is prescribed), until the trailing end is at -20 mm or the probe travel limit; then
1.5 s settle. Compiles its own copy of the settle-study harness model (settle_study.py is imported, not modified).
Scoring (slot frame, floor at z=0): trailing pad x (bottom face), lowest point, tilt, stable/inside/partner clearance.
Usage: python -B tools/insert_study/probe_push_physics.py --out DIR --label NAME [--harness /home/r2r/nissan-dev-Dvv5A9WN]"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
import xml.etree.ElementTree as ET

ap = argparse.ArgumentParser()
ap.add_argument('--harness', default='/home/r2r/nissan-dev-Dvv5A9WN')
ap.add_argument('--out', required=True)
ap.add_argument('--label', required=True)
ap.add_argument('--release-x', type=float, default=-90.0)
ap.add_argument('--target-x', type=float, default=-20.0)
ap.add_argument('--speed-mm-s', type=float, default=15.0)
ap.add_argument('--probe-r-mm', type=float, default=12.0)
a = ap.parse_args()
sys.path.insert(0, a.harness)
import settle_study as S
from build import ROOT as TRIM_ROOT, add_rack, add_trim

scene = S.manifest()
slot_ids = [s['id'] for s in scene['racks'][1]['slots']]
idx = slot_ids.index('D01')
dest = scene['racks'][1]['slots'][idx]
part = next(p for p in scene['parts'] if p['id'] == 'part1')
p_ = dict(part, id='scanned')

# compile: the settle-study rack and part (copied build, not modified) plus a mocap probe body
root = ET.Element('mujoco', model='probe trial')
ET.SubElement(root, 'option', timestep='.001', integrator='implicitfast', solver='Newton', iterations='50',
              cone='elliptic', impratio='50', gravity='0 0 -9.81')
ET.SubElement(root, 'asset')
w = ET.SubElement(root, 'worldbody')
add_rack(w, scene['racks'][1])
a_el = root.find('asset')
for suffix, path in [('_skin', p_['visual'])] + [('_h%d' % j, h) for j, h in enumerate(p_['collision'])]:
    ET.SubElement(a_el, 'mesh', name='scanned' + suffix, file=str(TRIM_ROOT / path), inertia='shell')
add_trim(w, {'pos': [0, 0, 0], 'quat': [1, 0, 0, 0]}, p_, 'scanned')
pb = ET.SubElement(w, 'body', name='probe', mocap='true', pos='0 0 0')
ET.SubElement(pb, 'geom', name='probe_geom', type='sphere', size=str(a.probe_r_mm * 1e-3), contype='2', conaffinity='2',
              friction='.65 .002 .0001', rgba='1 0 0 1', density='0')
model = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
S.set_profile(model, 'stick')
s = scene['racks'][1]['slots'][idx]
base = S.origin(s)
v = S.body_cloud(model, model.body('scanned').id)          # body-frame collision vertices (CAD)
bid = model.body('scanned').id
pid = model.body('probe').id
mid = model.body('probe').mocapid[0]
pose = base + S.placed(S.quat([90, 0, 0]), v, offsetmm=a.release_x, side_mm=0, zoffmm=2)
d = mj.MjData(model)
d.qpos[:7] = pose
d.qpos[0] -= S.SPAN
d.xfrc_applied[bid, 2] = 9.81 * model.body_mass[bid]
mj.mj_forward(model, d)
# feed to the release pose (straight feed with COM support, as the harness does), then release
for direction in (1, -1):
    d.xfrc_applied[bid, 0] = model.body_mass[bid] * direction * S.SPAN / (S.HALF * S.HALF)
    for _ in range(round(S.HALF / model.opt.timestep)):
        mj.mj_step(model, d)
d.xfrc_applied[bid, :] = 0.0
d.qpos[:7] = pose
d.qvel[:6] = 0
mj.mj_forward(model, d)
# settle first (the probe parked far behind the part, no contact), then build the probe path from the MEASURED
# post-settle pose (estimate stand-in: the sim state read through the same interface the planner would use)
park = np.array([-0.60, pose[1], pose[2]])
mocap = d.mocap_pos
d.mocap_pos[mid] = park
mj.mj_forward(model, d)
t = 0.0
dt = model.opt.timestep
for _ in range(int(1.0 / dt)):
    mj.mj_step(model, d)
    t += dt
q_meas = d.qpos[:7].copy()
R_meas = S.mat(q_meas[3:7])
com_y = float(part['com_m'][1])
xmin = v[:, 0].min()
face = v[v[:, 0] <= xmin + 0.005]
pt_b = face[np.argmin(np.abs(face[:, 1] - com_y))]
d_axis = R_meas @ np.array([1., 0., 0.])                   # inclined part axis (world), from the measured pose
p_face = q_meas[:3] + R_meas @ pt_b
n_out = -d_axis
c0 = p_face + (a.probe_r_mm * 1e-3 + 0.002) * n_out        # 2 mm behind the trailing-end face
def tail_x(q):
    Rq = S.mat(q[3:7])
    return float((v @ Rq.T + q[:3])[:, 0].min())
target = a.target_x * 1e-3
s_need = max(0.0, (target - tail_x(q_meas)) / max(d_axis[0], 1e-6))
speed = a.speed_mm_s * 1e-3
T_push = s_need / speed
log = dict(label=a.label, release_trailing_end_mm=a.release_x, measured_tail_x_mm=round(1e3 * tail_x(q_meas), 2),
           probe_start_mm=np.round(1e3 * c0, 1).tolist(), probe_axis_world=np.round(d_axis, 4).tolist(),
           push_travel_axis_mm=round(1e3 * s_need, 2), push_time_s=round(T_push, 2), speed_mm_s=a.speed_mm_s, tracks=[])
d.mocap_pos[mid] = c0
for _ in range(int(0.2 / dt)):                             # move the probe in (no contact expected)
    mj.mj_step(model, d)
    t += dt
record_t0 = t
def record(tag):
    q = d.qpos[:7].copy()
    Rq = S.mat(q[3:7])
    W = v @ Rq.T + q[:3] - base[:3]                           # slot frame
    zmin = float(W[:, 2].min())
    bottom = W[W[:, 2] < zmin + 0.002]
    pad = float(bottom[:, 0].min())
    tilt = float(np.degrees(np.arcsin(np.clip(Rq[2, 0], -1, 1))))
    contacts = int(sum(1 for c in d.contact if pid >= 0 and (model.geom_bodyid[c.geom[0]] == pid or model.geom_bodyid[c.geom[1]] == pid)))
    log['tracks'].append(dict(t=tag, tail_x_mm=round(1e3 * float(W[:, 0].min()), 2), pad_x_mm=round(1e3 * pad, 2),
                              lowest_mm=round(1e3 * zmin, 2), elev_deg=round(tilt, 2), probe_contacts=contacts,
                              probe_mm=np.round(1e3 * d.mocap_pos[mid], 1).tolist()))


hist = []
record(round(t, 2))
steps = int(round(T_push / dt))
for k in range(steps):                                     # commanded probe positions along the axis
    s_k = speed * (k + 1) * dt
    d.mocap_pos[mid] = c0 + s_k * d_axis
    mj.mj_step(model, d)
    t += dt
    if k % int(0.5 / dt) == 0:
        record(round(t, 2))
for _ in range(int(1.5 / dt)):                             # probe holds, part settles
    mj.mj_step(model, d)
    t += dt
    hist.append(d.qpos[:7].copy())
record(round(t, 2))
hist = np.asarray(hist)
span = float(np.linalg.norm(np.ptp(hist[:, :3], axis=0)) * 1e3) if len(hist) else None
final = d.qpos[:7].copy()
Rf = S.mat(final[3:7])
ang = float(np.degrees(2 * np.arccos(np.clip(np.abs(np.einsum('ij,j->i', hist[:, 3:], final[3:])), 0, 1).min()))) if len(hist) else None
Wf = v @ Rf.T + final[:3] - base[:3]
depth, width, height = s['size']
lo, hi = Wf.min(0), Wf.max(0)
inside = bool(lo[0] >= -0.0005 and hi[0] <= depth + 0.0005 and lo[1] >= -width / 2 - 0.0005 and hi[1] <= width / 2 + 0.0005 and lo[2] >= -0.0005 and hi[2] <= height + 0.0005)
clr_left = width / 2 - hi[1]
clr_right = lo[1] + width / 2
partner = clr_right if clr_left < 0.001 else clr_left
log['final'] = dict(pad_x_mm=round(1e3 * float(Wf[Wf[:, 2] < Wf[:, 2].min() + 0.002, 0].min()), 2),
                    tail_x_mm=round(1e3 * float(lo[0]), 2), lowest_mm=round(1e3 * float(lo[2]), 2),
                    elev_deg=round(float(np.degrees(np.arcsin(np.clip(Rf[2, 0], -1, 1)))), 2),
                    span_mm_last_1p5s=None if span is None else round(span, 3),
                    angle_deg_last_1p5s=None if ang is None else round(ang, 3),
                    stable=bool(span is not None and span < 2 and ang < 1), inside=inside,
                    lean_side=('left (+Y)' if clr_left < 0.001 else 'right (-Y)' if clr_right < 0.001 else 'none'),
                    partner_free_width_mm=round(1e3 * float(partner), 2),
                    partner_half_clear=bool(1e3 * partner >= S.PARTNER_NEED_MM),
                    both_pads_over_floor=bool(1e3 * float(lo[0]) >= 5.0 or 1e3 * float(Wf[Wf[:, 2] < Wf[:, 2].min() + 0.002, 0].min()) >= 5.0),
                    warnings=int(sum(w.number for w in d.warning)))
out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
(out / (a.label + '.json')).write_text(json.dumps(log, indent=1, default=float))
print(json.dumps(log['final']), flush=True)
print('push axis travel mm', log['push_travel_axis_mm'], 'time', log['push_time_s'], flush=True)
