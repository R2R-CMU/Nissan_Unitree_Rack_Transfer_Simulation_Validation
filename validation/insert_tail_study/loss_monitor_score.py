"""Score trimstack.part_monitor on recorded runs. Offline; reads recorded bus data and truth for scoring only.

Usage (paths as arguments, one set per call):
  TRIM_PART_MONITOR=1 python -B validation/insert_tail_study/loss_monitor_score.py KIND RUN_DIR [RUN_DIR ...]
  KIND is 'loss' or 'kept'. The monitor sees only bus.npz sensors (encoders, columns 36-42) and ctrl (torque commands,
  columns 36-42 in actuator order) from the carry start onward. The carry start is the first 'Carry posture' sample of
  the recorded policy phase label. Truth (trajectory.npz part and pelvis) is used after the monitor has run, only to
  score: drop15 is the first 25 fps sample where the part sits 15 cm below its height at t = 20 s (the loss time, as
  the loss-time reader computes it), and onset is
  the first 25 fps sample, in the 3 s before drop15, where the part-to-pelvis distance is more than 5 mm from its
  level 1.5 to 3 s before drop15.
Output: one JSON line per run.
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
from trimstack import part_monitor as pm  # noqa: E402

PART_COL = 148          # free-joint slot of the carried part (qpos), as in the loss study
ONSET_MM = 0.005
DETECT_WINDOW_S = 0.3
ONSET_TOL_S = 0.05


def truth(run):
    d = np.load(os.path.join(run, 'trajectory.npz'), allow_pickle=True)
    q, t, ph = d['qpos'], d['time'], d['phase']
    rp = q[:, PART_COL:PART_COL+3] - q[:, :3]
    dist, z = np.linalg.norm(rp, axis=1), rp[:, 2]
    zabs = q[:, PART_COL+2]
    arm = next((float(t[i]) for i, p in enumerate(ph) if str(p).startswith('Carry posture')), None)
    return t, dist, zabs, arm


def score(kind, run):
    if not pm.enabled():
        raise SystemExit('set TRIM_PART_MONITOR=1: with the flag off the monitor never acts')
    t, dist, z, arm = truth(run)
    out = dict(run=os.path.basename(run), kind=kind)
    if arm is None:
        return dict(out, outcome='unscorable', error='no carry posture phase')
    bus = np.load(os.path.join(run, 'bus.npz'))
    sensors, ctrl = bus['sensors'], bus['ctrl']
    k_arm, k_ref = int(round(arm * 1000)), int(round((arm + pm.REF_S) * 1000))
    ref_q = [pm.bus_inputs(sensors[k], ctrl[k])[0] for k in range(k_arm, k_ref)]
    ref_t = [pm.bus_inputs(sensors[k], ctrl[k])[1] for k in range(k_arm, k_ref)]
    mon = pm.from_window(np.array(ref_q), np.array(ref_t))
    out['armed'] = mon is not None
    if mon is None:
        out['alarm_t'] = None
        out['outcome'] = 'never_armed' if kind == 'loss' else 'kept_not_armed'
        out['false_alarm'] = False
        return out
    status_counts = {}
    alarm_t = None
    for k in range(k_ref, len(sensors)):   # monitor runs from the end of the reference window (arm + REF_S)
        q, tau = pm.bus_inputs(sensors[k], ctrl[k])
        st = mon.update(k * 0.001, q, tau)
        status_counts[st] = status_counts.get(st, 0) + 1
        if st == 'alarm':
            alarm_t = k * 0.001
            break
    out['alarm_t'] = None if alarm_t is None else round(alarm_t, 3)
    out['status_counts'] = status_counts
    out['alarm'] = mon.alarm
    if kind == 'kept':
        out['false_alarm'] = alarm_t is not None
        return out
    out['outcome'] = 'missed'

    # loss: scoring truth only
    carry_z = np.median(z[(t > 19.9) & (t < 20.1)])     # same reference as the loss-time reader (t = 20 s)
    below = np.where((t > arm) & (z < carry_z - 0.15))[0]
    drop = float(t[below[0]]) if len(below) else None
    out['drop15_t'] = None if drop is None else round(drop, 3)
    if drop is None:
        out['outcome'] = 'unscorable' if alarm_t is None else 'unscorable_alarm_no_drop15'
        return out
    if drop is not None:
        w = (t >= drop - 3.0) & (t <= drop - 1.5)
        base = float(np.median(dist[w]))
        cand = np.where((t >= drop - 3.0) & (t <= drop) & (np.abs(dist - base) > ONSET_MM))[0]
        onset = float(t[cand[0]]) if len(cand) else None
        out['onset_t'] = None if onset is None else round(onset, 3)
        if alarm_t is not None:
            out['lat_vs_drop15'] = round(alarm_t - drop, 3)
            out['lat_vs_onset'] = None if onset is None else round(alarm_t - onset, 3)
            if onset is None:
                out['outcome'] = 'unscorable_no_onset'
            elif alarm_t < onset - ONSET_TOL_S:
                out['outcome'] = 'early'
            elif alarm_t > drop + DETECT_WINDOW_S:
                out['outcome'] = 'late'
            else:
                out['outcome'] = 'detected'
    return out


if __name__ == '__main__':
    kind, runs = sys.argv[1], sys.argv[2:]
    for r in runs:
        print(json.dumps(score(kind, r)))
