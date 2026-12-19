"""B3 closed-loop end-face probe trial (robot-free, fixed base). Part1 released at the tail-down rest (trailing end -90 mm,
roll 90, the release-map pose, optional release jitter by seed). After a 1.0 s settle, every control step (20 ms) the probe
(12 mm sphere, mocap, commanded positions only) is re-aimed at the CURRENT trailing-end face along the CURRENT long axis,
with a push offset into the face (--offset-mm). Speed-limited (--speed-mm-s). Stall: no tail progress for 1 s -> stop.
Stages: push to the first target (--target1, default -20 mm), then the finish push to +6 mm (--target2, same rules).
Pose input is the simulator state plus a constant bias of 0 (STAND-IN for the wrist-camera estimate; labelled).
Contact height on the trailing face: low third (body y near the 1/6 quantile), COM height, high third (5/6 quantile);
the body y axis maps to world z (CAD y). settle_study.py is imported, not modified.
Usage: python -B tools/insert_study/probe_closed_loop.py --out DIR --label NAME --contact low|com|high --speed-mm-s 20 --seed 0"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
import xml.etree.ElementTree as ET

ap = argparse.ArgumentParser()
ap.add_argument('--harness', default='/home/r2r/nissan-dev-Dvv5A9WN')
ap.add_argument('--out', required=True)
ap.add_argument('--label', required=True)
ap.add_argument('--contact', default='com', choices=['low', 'com', 'high'])
ap.add_argument('--speed-mm-s', type=float, default=20.0)
ap.add_argument('--offset-mm', type=float, default=3.0)
ap.add_argument('--release-x', type=float, default=-90.0)
ap.add_argument('--target1', type=float, default=-20.0)
ap.add_argument('--target2', type=float, default=6.0)
ap.add_argument('--probe-r-mm', type=float, default=12.0)
ap.add_argument('--seed', type=int, default=-1, help='release jitter seed (-1: nominal, no jitter)')
ap.add_argument('--direction', default='axis', choices=['axis', 'horizontal'],
                help='push along the part long axis (B3) or world +x with no vertical component (B4)')
ap.add_argument('--stall-s', type=float, default=1.0)
ap.add_argument('--max-s', type=float, default=40.0)
a = ap.parse_args()
sys.path.insert(0, a.harness)
import settle_study as S
from build import ROOT as TRIM_ROOT, add_rack, add_trim

scene = S.manifest()
slot_ids = [s['id'] for s in scene['racks'][1]['slots']]
idx = slot_ids.index('D01')
part = next(p for p in scene['parts'] if p['id'] == 'part1')
p_ = dict(part, id='scanned')
root = ET.Element('mujoco', model='closed loop probe')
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
v = S.body_cloud(model, model.body('scanned').id)          # body-frame CAD collision vertices
bid = model.body('scanned').id
pid = model.body('probe').id
mid = model.body('probe').mocapid[0]
ang = [90, 0, 0]
pose = base + S.placed(S.quat(ang), v, offsetmm=a.release_x, side_mm=0, zoffmm=2)
if a.seed >= 0:                                            # the release-map jitter (same draw order)
    rng = np.random.default_rng(a.seed)
    jit = (rng.uniform(-.002, .002), rng.uniform(-.002, .002), rng.uniform(-.5, .5))
    pose[0] += jit[0]
    pose[1] += jit[1]
    delta = np.zeros(4)
    mj.mju_axisAngle2Quat(delta, np.array([0., 0., 1.]), np.deg2rad(jit[2]))
    qo = np.zeros(4)
    mj.mju_mulQuat(qo, delta, pose[3:7].copy())
    pose[3:7] = qo
d = mj.MjData(model)
d.qpos[:7] = pose
d.qpos[0] -= S.SPAN
d.xfrc_applied[bid, 2] = 9.81 * model.body_mass[bid]
mj.mj_forward(model, d)
for direction in (1, -1):                                  # straight feed with COM support, then release
    d.xfrc_applied[bid, 0] = model.body_mass[bid] * direction * S.SPAN / (S.HALF * S.HALF)
    for _ in range(round(S.HALF / model.opt.timestep)):
        mj.mj_step(model, d)
d.xfrc_applied[bid, :] = 0.0
dt = model.opt.timestep
com_y = float(part['com_m'][1])
d.qpos[:7] = pose
d.qvel[:6] = 0
d.mocap_pos[mid] = [-0.60, pose[1], pose[2]]
mj.mj_forward(model, d)
t = 0.0
for _ in range(int(1.0 / dt)):                             # settle, probe parked far behind
    mj.mj_step(model, d)
    t += dt

def pose_now():
    return d.qpos[:7].copy()

def tail_face(q):
    """Trailing-end face point for the chosen contact height, from the CURRENT pose (body frame -> world)."""
    Rq = S.mat(q[3:7])
    face_b = v[v[:, 0] <= v[:, 0].min() + 0.005]
    ys = face_b[:, 1]
    if a.contact == 'low':
        yt = np.quantile(ys, 1 / 6)
    elif a.contact == 'high':
        yt = np.quantile(ys, 5 / 6)
    else:
        yt = com_y
    pt_b = face_b[np.argmin(np.abs(ys - yt))]
    axis = Rq @ np.array([1., 0., 0.]) if a.direction == 'axis' else np.array([1., 0., 0.])
    return q[:3] + Rq @ pt_b, axis, Rq

def tail_x(q):
    Rq = S.mat(q[3:7])
    return float((v @ Rq.T + q[:3])[:, 0].min())

def trace(tag, stage):
    q = pose_now()
    Rq = S.mat(q[3:7])
    W = v @ Rq.T + q[:3] - base[:3]
    zmin = float(W[:, 2].min())
    low = W[W[:, 2] < zmin + 0.002]
    pad = float(low[:, 0].min())
    tail = W[:, 0].min()
    elev = float(np.degrees(np.arcsin(np.clip(Rq[2, 0], -1, 1))))
    cons = int(sum(1 for c in d.contact if (model.geom_bodyid[c.geom[0]] == pid or model.geom_bodyid[c.geom[1]] == pid)))
    log['trace'].append(dict(t=round(tag, 2), stage=stage, tail_x_mm=round(1e3 * float(tail), 2), pad_x_mm=round(1e3 * pad, 2),
                             lowest_mm=round(1e3 * zmin, 2), elev_deg=round(elev, 2), probe_contacts=cons,
                             probe_mm=np.round(1e3 * d.mocap_pos[mid], 1).tolist()))

log = dict(label=a.label, contact=a.contact, direction=a.direction, speed_mm_s=a.speed_mm_s, offset_mm=a.offset_mm, seed=a.seed,
           pose_input='simulator state + constant bias 0 (STAND-IN for the wrist-camera estimate)',
           release_x_mm=a.release_x, trace=[], stages=[])
trace(t, 'settled')
speed = a.speed_mm_s * 1e-3
ctrl_steps = int(round(0.02 / dt))
r = a.probe_r_mm * 1e-3
cur = d.mocap_pos[mid].copy()
for target_mm, name in [(a.target1, 'push1'), (a.target2, 'finish')]:
    target = target_mm * 1e-3
    stalled = False
    trace_next = t
    # approach: commanded at 100 mm/s until the probe is 10 mm short of the aimed contact point (not a part trajectory)
    while True:
        q = pose_now()
        face, axis, Rq = tail_face(q)
        desired = face + (r - a.offset_mm * 1e-3) * (-axis)
        gap = np.linalg.norm(desired - cur)
        if gap < 0.010:
            break
        cap = 0.100 * 0.02
        step = desired - cur
        cur = cur + (step / gap * min(cap, gap))
        d.mocap_pos[mid] = cur
        for _ in range(ctrl_steps):
            mj.mj_step(model, d)
            t += dt
    best = tail_x(pose_now())
    t_prog = t
    stage_t0 = t
    while True:
        q = pose_now()
        if tail_x(q) >= target:
            break
        if t - t_prog > a.stall_s:
            stalled = True
            break
        if t - stage_t0 > a.max_s:
            stalled = True
            break
        face, axis, Rq = tail_face(q)
        desired = face + (r - a.offset_mm * 1e-3) * (-axis)   # centre sits offset_mm inside the face
        step = desired - cur
        dist = np.linalg.norm(step)
        cap = speed * 0.02
        if dist > cap:
            step = step / dist * cap
        cur = cur + step
        d.mocap_pos[mid] = cur
        for _ in range(ctrl_steps):
            mj.mj_step(model, d)
            t += dt
        tx = tail_x(pose_now())
        if tx > best + 0.0005:
            best = tx
            t_prog = t
        if t >= trace_next:
            trace(t, name)
            trace_next = t + 0.5
    log['stages'].append(dict(name=name, target_mm=target_mm, reached=bool(tail_x(pose_now()) >= target),
                              stalled=stalled, t_end_s=round(t, 2), tail_x_end_mm=round(1e3 * tail_x(pose_now()), 2)))
    trace(t, name + '_end')
# hold: probe stays put (no further commands); the part settles
hist = []
for _ in range(int(1.5 / dt)):
    mj.mj_step(model, d)
    t += dt
    hist.append(pose_now())
trace(t, 'hold_end')
hist = np.asarray(hist)
final = pose_now()
Rf = S.mat(final[3:7])
span = float(np.linalg.norm(np.ptp(hist[:, :3], axis=0)) * 1e3)
ang_f = float(np.degrees(2 * np.arccos(np.clip(np.abs(hist[:, 3:] @ final[3:]), 0, 1).min())))
Wf = v @ Rf.T + final[:3] - base[:3]
depth, width, height = s['size']
lo, hi = Wf.min(0), Wf.max(0)
inside = bool(lo[0] >= -0.0005 and hi[0] <= depth + 0.0005 and lo[1] >= -width / 2 - 0.0005 and hi[1] <= width / 2 + 0.0005 and lo[2] >= -0.0005 and hi[2] <= height + 0.0005)
clr_left = width / 2 - hi[1]
clr_right = lo[1] + width / 2
partner = clr_right if clr_left < 0.001 else clr_left
low = Wf[Wf[:, 2] < Wf[:, 2].min() + 0.002]
log['place_eval'] = dict(tail_x_mm=round(1e3 * float(lo[0]), 2), pad_x_mm=round(1e3 * float(low[:, 0].min()), 2),
                         both_pads_over_floor=bool(1e3 * float(low[:, 0].min()) >= 5.0),
                         lowest_mm=round(1e3 * float(lo[2]), 2),
                         elev_deg=round(float(np.degrees(np.arcsin(np.clip(Rf[2, 0], -1, 1)))), 2),
                         span_mm_last_1p5s=round(span, 3), angle_deg_last_1p5s=round(ang_f, 3),
                         stable=bool(span < 2 and ang_f < 1), inside=inside,
                         lean_side=('left (+Y)' if clr_left < 0.001 else 'right (-Y)' if clr_right < 0.001 else 'none'),
                         partner_free_width_mm=round(1e3 * float(partner), 2),
                         partner_half_clear=bool(1e3 * partner >= S.PARTNER_NEED_MM),
                         finish_to_plus6=bool(any(st['name'] == 'finish' and st['reached'] for st in log['stages'])),
                         warnings=int(sum(w.number for w in d.warning)))
out = Path(a.out)
out.mkdir(parents=True, exist_ok=True)
(out / (a.label + '.json')).write_text(json.dumps(log, indent=1, default=float))
print(json.dumps(dict(label=a.label, stages=log['stages'], place_eval=log['place_eval'])), flush=True)
