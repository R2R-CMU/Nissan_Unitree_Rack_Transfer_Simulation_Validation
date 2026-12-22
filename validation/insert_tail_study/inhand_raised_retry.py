"""DEVELOPMENT (validation/insert_tail_study/INHAND_RAISED_NOTES.md, "Follow-up 3c"). Retry, fixed-bias and library-start
tests on finished runs' dock frames. Rule R1 (inhand_raised_refine.rule_r1) unchanged. Truth is used only to render the
frame from the recorded state and to score.

Modes:
  retry  conditions A and B. Start = the policy's stored dock estimate. Up to three frames per image (A: noise seeds 1011,
         1012, 1013; B: seeds 1014, 1015, 1016 with a fixed +0.6 mm depth bias on valid pixels). First accepted frame counts.
  lib    condition C. Start = the library in-hand pose recorded at grasp (carry event 'inhand', source library) with six
         perturbations about G; one frame (noise seed 1001). For the part-held refusals.

Run locations come from the environment (never written here):
  INHAND_RETRY_RUNS  JSON {"<label>": "<run dir>"} for mode retry (selected dock records)
  INHAND_LIB_RUNS    JSON {"<label>": "<run dir>"} for mode lib (part-held refusals)
  INHAND_RAISED_SCRATCH  scratch directory for output

Usage: python -B inhand_raised_retry.py --mode retry|lib --bias 0|0.6 --out JSON
"""
import argparse
import json
import os
import re
import sys
import time
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
os.environ.setdefault('OMP_NUM_THREADS', '2')
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]))

import mujoco as mj                                   # noqa: E402
import numpy as np                                    # noqa: E402
from scipy.spatial.transform import Rotation          # noqa: E402

import inhand_raised_robust as RB                     # noqa: E402
import inhand_raised_refine as RF                     # noqa: E402
import inhand_raised_study as S                       # noqa: E402
from trimstack import inhand                          # noqa: E402

LIB_RE = re.compile(r"'inhand': \{'source': 'library', 'pos': \[([^\]]+)\], 'quat': \[([^\]]+)\]")
DRAWS = {0.0: (1011, 1012, 1013), 0.6: (1014, 1015, 1016)}


def slot_of(run):
    """The run's own part slot (config.json). Never the study default."""
    return json.loads((run / 'config.json').read_text())['slot']


def part_points_for(vroot, slot):
    """Part-frame reference points from the run's own slot CAD (same construction as inhand_raised_study.part_points)."""
    V, _, _ = inhand._cad(S.cad_path(vroot, slot))
    c = V.mean(axis=0)
    _, _, vt = np.linalg.svd(V - c, full_matrices=False)
    ax = vt[0]
    s_ = (V - c) @ ax
    return {'origin': np.zeros(3), 'end_lo': c + ax * s_.min(), 'end_hi': c + ax * s_.max(), 'axis': ax}


def truth_for(m, d, q, slot):
    """Wrist-to-part transform for the run's own part body (part_<slot>), and the wrist world rotation."""
    body = 'part_%s' % slot
    d.qpos[:] = q
    mj.mj_kinematics(m, d)
    Tw = S.world_T(m, d, S.HAND_BODY)
    Tp = S.world_T(m, d, body)
    return np.linalg.inv(Tw) @ Tp, Tw[:3, :3].copy()


def library_pose(run):
    """Library in-hand pose at grasp: pos (m) and quat (wxyz, MuJoCo order) from the carry event; wrist-to-part T."""
    audit = json.loads((run / 'audit.json').read_text())['carry']
    for e in audit.get('policy_events', []):
        m = LIB_RE.search(json.dumps(e))
        if m:
            pos = np.array([float(x) for x in m.group(1).split(',')])
            q = np.array([float(x) for x in m.group(2).split(',')])
            T = np.eye(4)
            # carry_plan.inhand_from_library writes the quaternion with mju_mat2Quat: MuJoCo order wxyz
            T[:3, :3] = Rotation.from_quat(np.roll(q, -1)).as_matrix()
            T[:3, 3] = pos
            return T
    return None


def measure(run, prior, t_dock, draw_seed, bias_mm, f_px):
    vroot = run / 'wrist_root'
    traj = np.load(run / 'trajectory.npz', allow_pickle=True)
    times = np.asarray(traj['time'], float)
    qall = np.asarray(traj['qpos'], float)
    i = int(np.argmin(np.abs(times - t_dock)))
    q = qall[i]
    sensor = S.re_.WristSensor(vroot)
    cal = S.re_.calibration_for(vroot, run / 'inhand_calibration.json')
    calib = dict(X=cal['X'], cov=cal['cov'])
    slot = slot_of(run)
    cad = S.cad_path(vroot, slot)
    POINTS = part_points_for(vroot, slot)
    truth, Rw = truth_for(sensor.m, sensor.d, q, slot)
    audit_path = run / 'audit.json'
    lost = json.loads(audit_path.read_text()).get('carry', {}).get('lost_part') if audit_path.exists() else None
    held = lost is not True   # unknown or false: the dock estimate was accepted, so the part is taken as held
    dist_m = float(np.linalg.norm(truth[:3, 3]))
    if held and dist_m >= 0.6:
        raise AssertionError('part marked held but wrist-to-part %.3f m (slot %s)' % (dist_m, slot))
    depth, _ = RB.n1_frame(sensor, q, float(times[i]), draw_seed, t_dock, f_px)
    if bias_mm:
        valid = depth > 0
        depth = depth.copy()
        depth[valid] += bias_mm / 1000.
    V, N, P, c = inhand.observed_points(vroot, 'wrist_cam', depth, q[7:50], prior, cad, calib)
    pivot = (prior @ np.append(RB.G_PART_MM * 1e-3, 1.))[:3]
    starts = [prior]
    for ax in np.eye(3):
        for sg in (-1., 1.):
            Rm = Rotation.from_rotvec(np.radians(RB.START_ROT_DEG * sg) * ax).as_matrix()
            starts.append(RB.about_point(Rm, pivot) @ prior)
    acc = []
    for Ps in starts:
        r = RB.est(vroot, depth, q, Ps, calib, cad, True)
        if r['ok']:
            acc.append(np.asarray(r['T'], float))
    T, why = RF.rule_r1(V, N, P, c, acc) if acc else (None, 'no_accepted_start')
    rec = dict(slot=slot, wrist_to_part_m=round(dist_m, 3), reason=why, accepted_starts=len(acc), starts=len(starts),
               prior_offset_mm=round(float(np.linalg.norm(prior[:3, 3] - truth[:3, 3]) * 1e3), 2))
    if T is not None:
        e = S.pose_error(T, truth, Rw, POINTS)
        rec.update(origin_mm=round(float(e['origin_mm']), 4), mag_deg=round(float(e['rot']['mag_deg']), 4),
                   wrong=bool(e['origin_mm'] > S.WRONG_MM or e['rot']['mag_deg'] > S.WRONG_DEG))
    sensor.close()
    return rec


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', required=True, choices=('retry', 'lib'))
    ap.add_argument('--bias', type=float, default=0.0)
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    if a.mode == 'lib' and a.bias:
        raise SystemExit('lib mode takes no bias')
    f_px = float(S.inhand.intrinsics(S.re_.FRAME_HW)[0, 0])
    out = dict(mode=a.mode, bias_mm=a.bias, rows=[])
    if a.mode == 'retry':
        runs = json.loads(os.environ.get('INHAND_RETRY_RUNS', '{}'))
        if not runs:
            raise SystemExit('INHAND_RETRY_RUNS is empty')
        for label, d in runs.items():
            run = Path(d)
            dock = json.loads((run / 'inhand_dock.json').read_text())
            prior = np.asarray(dock['in_hand']['T_wrist_part'], float)
            t_dock = float(dock['t'])
            for seed in DRAWS[a.bias]:
                t0 = time.perf_counter()
                rec = dict(label=label, seed=seed, **measure(run, prior, t_dock, seed, a.bias, f_px))
                rec['wall_s'] = round(time.perf_counter() - t0, 1)
                out['rows'].append(rec)
                print(json.dumps(rec), flush=True)
                Path(a.out).write_text(json.dumps(out, indent=1))
                if rec['reason'] == 'ok':
                    break
    else:
        runs = json.loads(os.environ.get('INHAND_LIB_RUNS', '{}'))
        if not runs:
            raise SystemExit('INHAND_LIB_RUNS is empty')
        for label, d in runs.items():
            run = Path(d)
            dock = json.loads((run / 'inhand_dock.json').read_text())
            t_dock = float(dock['t'])
            prior = library_pose(run)
            if prior is None:
                out['rows'].append(dict(label=label, reason='no_library_pose'))
                continue
            t0 = time.perf_counter()
            rec = dict(label=label, seed=1001, **measure(run, prior, t_dock, 1001, 0.0, f_px))
            rec['wall_s'] = round(time.perf_counter() - t0, 1)
            out['rows'].append(rec)
            print(json.dumps(rec), flush=True)
            Path(a.out).write_text(json.dumps(out, indent=1))
    Path(a.out).write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
