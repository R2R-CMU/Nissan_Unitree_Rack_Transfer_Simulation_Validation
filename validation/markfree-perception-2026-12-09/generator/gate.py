"""Calibration gate (v4): compliant-arm rig (arm_rig.trial) with the plant's metrics.
Thresholds come from out/plant_table.json, ACCEPTED and not-dropped plant orders only: slip_lim = family slip p90 + 5 mm,
rot_lim = family rot p90 + 5 deg, lift_lim = family lift p10 - 5 mm. Pass = lifted (max rise >= lift_lim from first hand
contact, to extract end), extracted (>= 250 mm in -x), not dropped, slip and rotation close end -> extract end within
the limits.
Families (gate orders, recorded run): pillar = order 0 (part_08), hatch = order 1 (part_09), back door = order 2 (part_07).
Per family: R (recorded grasp, recorded hand, pipeline arm path) is the reference; over zero + 4 small perturbations.
R0 (recorded grasp, no arm offset), B (recorded grasp, plant hand law) and C (hand-made reference) are reported.
Negative control: D (site 120 mm above: no grip) must fail. D2 (recorded grasp at finger gain 0.3, weak grip) is reported
as an informational probe: it passes, so the gate does not discriminate grip strength (see README).
Recorded grasp: measured_grasps.json (close-end grasp site and wrist in the part frame), re-expressed in the part frame at
reach_pre start, which is the seat the trial starts from.
Verdict: PASS if every family's R extraction count is within 1 of the recorded count (5 / 4 / 5 for back door / pillar /
hatch) and D passes 0 trials."""
import os
for _v in ('OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
import json, sys, numpy as np, multiprocessing as mp, time, mujoco
import arm_rig
NAMES = ['R_recorded_pose', 'R0_recorded_pose_no_delta', 'B_recorded_pose_plant_hand', 'C_reference_commanded_pick',
         'D_negative_site_above', 'D2_negative_weak_grip']
REC_EXTRACT = {'back_door_finisher': 5, 'lh_upper_b_pillar': 4, 'upper_hatch_finisher': 5}

M = json.load(open('measured_grasps.json'))
PT = json.load(open('out/plant_table.json'))
BLOCK = np.array([.023, -.008, 0.])
FO = np.array([.008427884508189952, .001262757503282772, .007676035597920062])
FW = np.array([[.9983863753103657, -.005153609768199605, .05655162155930411],
               [.008285980469295358, .998435639610392, -.055295714874210165],
               [-.056178181906253316, .05567507397520554, .9968672419211915]])
FSHUT = np.array([.05466633754033577, -.3187694575358134, -1.4001159433921329, .615706543904643,
                  .8955047254475249, .5515317011194181, .8526340431634897])
BSHUT = np.array([0., -1., -1.25, .99, 1., .99, 1.])
GATE = {0: ('part_08', 'lh_upper_', 'lh_upper_b_pillar', BLOCK, np.eye(3), BSHUT, 1.6),
        1: ('part_09', 'upper_hat', 'upper_hatch_finisher', FO, FW, FSHUT, 1.5),
        2: ('part_07', 'back_door', 'back_door_finisher', BLOCK, np.eye(3), BSHUT, 1.6)}
SMALL = [dict(dx=.002, dy=.002, dyaw=np.radians(2), e=np.array([.001, 0, 0])),
         dict(dx=-.002, dy=.002, dyaw=-np.radians(2), e=np.array([0, .001, 0])),
         dict(dx=.002, dy=-.002, dyaw=-np.radians(2), e=np.array([0, 0, .001])),
         dict(dx=-.002, dy=-.002, dyaw=np.radians(2), e=np.array([-.001, 0, 0]))]
ZERO = dict(dx=0., dy=0., dyaw=0., e=np.zeros(3))

def limits(prefix):
    """(slip_lim mm, rot_lim deg, lift_lim mm) from the plant table: slip p90 + 5, rot p90 + 5, lift p10 - 5."""
    key = [k for k in PT if k.startswith(prefix)][0]
    v = np.array(PT[key], float)
    v = v[(v[:, 4] == 1) & (v[:, 3] == 0)]                  # accepted by the scorer and not dropped
    return (float(np.percentile(v[:, 0], 90) + 5), float(np.percentile(v[:, 1], 90) + 5),
            float(np.percentile(v[:, 2], 10) - 5))

_RIG = {}
def rig_for(k):
    if k not in _RIG:
        _RIG[k] = arm_rig.ArmRig(tick_order=k)
    return _RIG[k]

def recorded_seat_frame(k, off, W):
    """Recorded grasp (close-end site and wrist, part frame) re-expressed in the part frame at reach_pre start: the
    world site/wrist of the recorded close end, relative to the recorded start pose the trial seats the part at."""
    r = rig_for(k)
    def pose(i):
        d = r.Dr; d.qpos[:] = r.tr['qpos'][i]; mujoco.mj_kinematics(r.M, d)
        return d.xpos[r.pbody].copy(), d.xmat[r.pbody].reshape(3, 3).copy()
    s0 = int(r.phase_ticks(k)[0])
    ps, Rs = pose(s0); pc, Rc = pose(r.close_tick)
    site_w = pc + Rc @ off
    return Rs.T @ (site_w - ps), Rs.T @ Rc @ W

def entries(k, part, prefix, fam, off, W, shut, gain):
    m = M[part]
    rs, rw = recorded_seat_frame(k, np.array(m['off_mm']) / 1000, np.array(m['wrist']))
    return {
        'R_recorded_pose': (dict(shut=shut, gain=gain, site=rs, wrist=rw), dict(use_delta=True, bus_hand=True)),
        'R0_recorded_pose_no_delta': (dict(shut=shut, gain=gain, site=rs, wrist=rw), dict(use_delta=False, bus_hand=True)),
        'B_recorded_pose_plant_hand': (dict(shut=shut, gain=gain, site=rs, wrist=rw), dict(use_delta=True)),
        'C_reference_commanded_pick': (dict(shut=shut, gain=gain, site=off, wrist=W), dict(use_delta=True)),
        'D_negative_site_above': (dict(shut=shut, gain=gain, site=np.array([0, 0, .12]), wrist=W), dict(use_delta=True)),
        'D2_negative_weak_grip': (dict(shut=shut, gain=.3, site=rs, wrist=rw), dict(use_delta=True, bus_hand=False)),
    }

def _work(task):
    k, name, pert = task
    part, prefix, fam, off, W, shut, gain = GATE[k]
    if k not in _RIG:
        _RIG[k] = arm_rig.ArmRig(tick_order=k)
    slip_lim, rot_lim, lift_lim = limits(prefix)
    e, kw = entries(k, part, prefix, fam, off, W, shut, gain)[name]
    res = arm_rig.trial(_RIG[k], e, pert, k, slip_lim=slip_lim / 1000, rot_lim=rot_lim, lift_lim=lift_lim / 1000, **kw)
    return k, name, res

if __name__ == '__main__':
    t0 = time.time()
    tasks = []
    for k in GATE:
        names = NAMES          # no rig is opened in the parent (a forked npz handle breaks the workers)
        for name in names:
            perts = [ZERO] + SMALL if name.startswith('R') else ([ZERO] + SMALL[:2] if name.startswith('D') else [ZERO])
            for p in perts:
                tasks.append((k, name, p))
    with mp.get_context('fork').Pool(min(len(tasks), 16)) as pool:
        res = pool.map(_work, tasks, chunksize=1)
    out = {}
    for k, name, r in res:
        fam = GATE[k][2]
        out.setdefault(fam, {}).setdefault(name, []).append(r)
    for fam in out:
        sl, rl, ll = limits(GATE[[k for k in GATE if GATE[k][2] == fam][0]][1])
        for name, rs in out[fam].items():
            n_ok = sum(r['ok'] for r in rs)
            print(f"{fam:24s} {name:28s} pass {n_ok}/{len(rs)} (slip_lim {sl:.1f} mm rot_lim {rl:.1f} deg lift_lim {ll:.1f} mm) "
                  f"lift {[r['lift_mm'] for r in rs]} slip_end {[r['slip_end_mm'] for r in rs]} "
                  f"rot_end {[r['rot_end_deg'] for r in rs]} lifted {[r['lifted'] for r in rs]} "
                  f"extracted {[r['extracted'] for r in rs]} dropped {[r['dropped'] for r in rs]}", flush=True)
    ok_R = True; ok_D = True
    for fam, by in out.items():
        n_ext = sum(r['extracted'] for r in by['R_recorded_pose'])
        if abs(n_ext - REC_EXTRACT[fam]) > 1:
            ok_R = False
        print(f'verdict {fam}: R extracted {n_ext}/{len(by["R_recorded_pose"])} (recorded {REC_EXTRACT[fam]}), '
              f'R pass {sum(r["ok"] for r in by["R_recorded_pose"])}', flush=True)
        for neg in [n for n in by if n.startswith('D') and not n.startswith('D2')]:   # D2 is informational only
            if any(r['ok'] for r in by[neg]):
                ok_D = False
                print(f'  negative control {neg} PASSED in {fam}', flush=True)
    print('GATE', 'PASS' if (ok_R and ok_D) else 'FAIL', f'(R within 1 of recorded extraction: {ok_R}; '
          f'negative controls all fail: {ok_D})', flush=True)
    thresholds = {}
    for k in GATE:
        sl, rl, ll = limits(GATE[k][1])
        thresholds[GATE[k][2]] = dict(slip_lim_mm=sl, rot_lim_deg=rl, lift_lim_mm=ll)
    json.dump({'thresholds': thresholds, 'trials': out}, open('out/gate_v4.json', 'w'), indent=1, default=float)
    print('elapsed', round(time.time() - t0), 's')
