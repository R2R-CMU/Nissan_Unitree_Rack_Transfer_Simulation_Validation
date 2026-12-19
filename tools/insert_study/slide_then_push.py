"""V1 physics study (66784, sq 0.3, 0 mm): lower to the floor at the stop (grip held), slide +x with the grip (wrist
correction on, free-motion arm error recorded), separate (gradient direction), re-plan the fingertip push from the
measured post-release pose (stand-in: truth + 0 mm), push at <=15 mm/s with a cap of 2.5 x the slide's arm-error p95.
Usage: python -B tools/insert_study/slide_then_push.py --out DIR [--slide-mm 35] [--label V1]
Scratch outputs only; the caller chooses DIR."""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from trimstack.insert_bench import (Bench, DOCK_BASE, hold_truth, CANDIDATE_LIB, dest_slots, SETTLE_S, GRIP_MIN_N_M,
                                    BENCH_PART, make_rest)
from trimstack.engine import scene_for, model
from trimstack.job import ROOT
from trimstack.insert_plan import InsertPlanner, ROT_X_90, mj_quat_to_mat
from trimstack.motion import Unreachable
from trimstack.place_eval import score

ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--label', default='V1')
ap.add_argument('--slide-mm', type=float, default=35.)
ap.add_argument('--push-mm-s', type=float, default=15.)
a = ap.parse_args()
cid = 'part1-83-66784-c80'
slots = dest_slots(ROOT); dest = slots['D01']
P = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.17)
q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == cid)
segs = P.plan(q_hold, T_truth, cand, push=None, squeeze=0.3, raise_order='pitch', stop_insert=True, place=True,
              open_order='thumb_last', lean_wall=False, release_mode='open')
names = [s[0] for s in segs]
cmd = next(x for x in segs if x[0] == 'raise trim')[2][-1][-7:]
# closed-loop replan after the raise, as run_variant does (the open-loop raise leaves the part far off)
rest = make_rest(ROOT, cand, 'D01', (0., 0., 0.), 'insert', None, 0., 'pitch', cmd, 1.17, True, 'thumb_last', False, 'open')
bench = Bench(P, q_hold, T_truth)
bench.corr_on = True
bench.limp = False
bench.reset()
body = bench.m.body(BENCH_PART).id
com_w = bench.d.xpos[body] + bench.d.xmat[body].reshape(3, 3) @ P.com
arm_q = bench.d.qpos[:50].copy(); arm_q[-7:] = P.closed_posture(cand)
hold_a, hold_f = P.arm.bank(np.asarray([arm_q]), [P.mass], [com_w])
times, poses = [], []
settle = bench.run('settle', SETTLE_S, np.repeat(hold_a, 2, 0), np.repeat(hold_f, 2, 0), times, poses)
log = {'grip_before': settle['grip_min'], 'stages': []}
if settle['grip_min'] is None or settle['grip_min'] < GRIP_MIN_N_M:
    log['failed'] = 'grip check'
    raise SystemExit(json.dumps(log))

def pose_of(b):
    a0 = b.part_adr
    return b.d.qpos[a0:a0 + 3].copy(), mj_quat_to_mat(b.d.qpos[a0 + 3:a0 + 7])

def state(b, tag):
    p, R = pose_of(b)
    W = b.verts @ R.T + p
    zmin = float(W[:, 2].min())
    bottom = W[W[:, 2] < zmin + 0.002]
    tilt = float(np.degrees(np.arccos(np.clip((np.trace(R.T @ ROT_X_90) - 1) / 2, -1, 1))))
    rec = dict(tag=tag, origin_mm=np.round(1e3 * p, 1).tolist(), tilt_deg=round(tilt, 2),
               lowest_over_floor_mm=round(1e3 * (zmin - P.floor_z), 2), trailing_end_x_mm=round(1e3 * float(W[:, 0].min()), 1),
               trailing_pad_x_mm=round(1e3 * float(bottom[:, 0].min()), 1), hand_rack_ticks_total=int(sum(r['hand_rack_ticks'] for r in b.log)))
    log['stages'].append(rec)
    print(json.dumps(rec), flush=True)
    return rec

# 1. lower to contact with the grip held
pending = list(segs)
while pending:
    name, secs, ang, ff = pending.pop(0)
    if name in ('release', 'settle', 'retract', 'walk posture'):
        break
    rec = bench.run(name, secs, ang, ff, times, poses, trigger=(name == 'lower'), trace=False)
    state(bench, 'after ' + name)
    if name == 'raise trim' and not log.get('replanned'):
        # closed-loop replan from the measured posture, once; its own squeeze and raise are skipped (the part is
        # already raised), so the replan starts at the align
        log['replanned'] = True
        pending = [x for x in rest(bench) if x[0] not in ('squeeze', 'raise trim')]
        log['replan_stages'] = [x[0] for x in pending]
    if name == 'lower':
        log['lower_trigger'] = rec.get('trigger_tick')
        break
P.set_in_hand(bench.in_hand())                     # the slide and separation use the measured in-hand pose
state(bench, 'after lower (grip held)')

# 2. slide +x with the grip, free motion (arm error recorded, no stop)
q0 = bench.d.qpos[:50].copy()
p0, R0 = pose_of(bench)
dxs = np.arange(0.0, a.slide_mm * 1e-3 + 1e-9, 0.005)
targets = [P._wrist_for_part(ROT_X_90, p0 + np.array([dx, 0., 0.])) for dx in dxs]
qs = P._ik_track(q0, targets)
clear = [1e3 * P._hand_rack(q) for q in qs]
log['slide_hand_rack_min_mm'] = round(min(clear), 2)
if min(clear) < 5.0:
    log['failed'] = 'slide clearance %.1f mm' % min(clear)
    raise SystemExit(json.dumps(log))
secs = max(1.0, a.slide_mm * 1e-3 / 0.02)
slide_seg = P._bank_rows([('slide', secs, qs, [(p0 + np.array([dx, 0., 0.]), ROT_X_90) for dx in dxs])])[0]
for name, s_, ang, ff in slide_seg:
    rec = bench.run(name, s_, ang, ff, times, poses, trigger=True, thresh=1e3)   # records the arm error, never stops
    log['slide_arm_err_p95'] = rec.get('arm_err_p95')
    log['slide_arm_err_max'] = rec.get('arm_err_max')
cap = 2.5 * (rec.get('arm_err_p95') or 0.)
log['push_cap_rad'] = round(cap, 5)
state(bench, 'after slide (grip held)')

# 3. release separation (gradient direction), measured pose (stand-in: truth + 0 mm)
try:
    sep, sep_rep = P.plan_separate(bench.d.qpos[:50].copy(), bench.measured_part(np.zeros(3)), cand)
except Unreachable as e:
    log['failed'] = 'separation refused: %s' % e
    raise SystemExit(json.dumps(log))
log['separate_report'] = {k: sep_rep[k] for k in ('direction', 'lift_mm', 'rack_min_mm', 'part_min_mm')}
for name, s_, ang, ff in sep:
    bench.run(name, s_, ang, ff, times, poses, trigger=False)
state(bench, 'after separation (released)')

# 4. fingertip push re-plan from the measured post-release pose (stand-in), push at <=15 mm/s with the cap
try:
    push_segs, push_rep = P.plan_push_from(bench.d.qpos[:50].copy(), bench.measured_part(np.zeros(3)), cand)
except Unreachable as e:
    log['failed'] = 'push plan refused: %s' % e
    log['final_hand_rack_ticks'] = int(sum(r['hand_rack_ticks'] for r in bench.log))
    raise SystemExit(json.dumps(log))
log['push_plan_gate'] = push_rep.get('gate')
x_before = state(bench, 'before push')
for name, s_, ang, ff in push_segs:
    if name == 'push':
        s_ = s_ * (0.020 / (a.push_mm_s * 1e-3))      # slow the planned push to the requested speed
    rec = bench.run(name, s_, ang, ff, times, poses, trigger=(name == 'push'), thresh=cap if name == 'push' else 1e3)
    if name == 'push':
        log['push_cap_stopped'] = rec.get('trigger_tick') is not None
        log['push_arm_err_max'] = rec.get('arm_err_max')
    state(bench, 'after ' + name)

res = score(bench.verts, np.asarray(times), np.asarray(poses), dest, list(slots.values()), robot_touching=False, warnings=0)
log['final_place_eval'] = {k: v for k, v in res.items() if isinstance(v, (bool, int, float, str, type(None)))}
log['hand_rack_ticks_total'] = int(sum(r['hand_rack_ticks'] for r in bench.log))
out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
(out / (a.label + '.json')).write_text(json.dumps(log, indent=1, default=float))
print(json.dumps({k: log.get(k) for k in ('failed', 'slide_arm_err_p95', 'push_cap_rad', 'hand_rack_ticks_total')}))
