"""Step 1: clearance of the start, the straight-line raise and row 0 against the destination rack, per stance range,
and the step-in from each range to the 0.40 m stance (yaw 0 to 20 deg) with the row-0 posture held.
Kinematic only. Base: x = -range, y = 0, z = 0.78, yaw = heading. Output: JSON in the scratch directory given as argv[2].
usage: step1_sweep.py RANGES_CSV OUT_JSON"""
import sys, json, time, math
import numpy as np
import raise_core as RC

def quat_yaw(yaw):
    return np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])

def base_at(x, y, yaw, z=0.78):
    return np.concatenate([[x, y, z], quat_yaw(yaw)])

RACK_PAIRS = [('part', 'rack'), ('hand', 'rack'), ('rack', 'rsh'), ('elbow', 'rack'), ('rack', 'wrist'),
              ('rack', 'wristyaw'), ('leg', 'rack'), ('rack', 'torso')]

def pair_key(k):
    return tuple(sorted(k))

def interp_path(q0, q1, pitch0, pitch1, max_step=0.01):
    """Joint-space line (arm 7, waist yaw, waist roll, waist pitch) sampled so that no joint moves more than max_step."""
    a0 = np.concatenate([q0[0], q0[1], [pitch0]]); a1 = np.concatenate([q1[0], q1[1], [pitch1]])
    n = int(math.ceil(np.max(np.abs(a1 - a0)) / max_step)) + 1
    out = []
    for s in np.linspace(0, 1, n):
        out.append(a0 + s * (a1 - a0))
    return out

def state_vec(a):
    return a[:7], a[7:9], a[9]

def main(ranges, out_path):
    C = RC.Clearance()
    res = dict(frame='planner: rack plane x=0, base x=-range, y=0, z=0.78; joint line raise at <=0.01 rad per sample',
               ranges=ranges, rows=[])
    for r in ranges:
        t0 = time.time()
        base = base_at(-r, 0.0, 0.0)
        row = dict(range_m=r)
        # start: carry posture (walk row 488) at the walk pitch
        C.set_state(base, RC.CARRY_ARM, RC.CARRY_WAIST, RC.CARRY_PITCH)
        b_start, v_start = C.evaluate()
        row['start_min_mm'] = {'%s|%s' % k: round(v[0] * 1e3, 2) for k, v in sorted(b_start.items())}
        row['start_viol'] = [('%s|%s' % k, round(d * 1e3, 2), nm) for k, d, nm in v_start]
        # row 0 posture at this range (pitch -0.08 fixed by the route)
        C.set_state(base, RC.ROW0_ARM, RC.ROW0_WAIST, RC.PITCH_FIXED)
        b_r0, v_r0 = C.evaluate()
        row['row0_min_mm'] = {'%s|%s' % k: round(v[0] * 1e3, 2) for k, v in sorted(b_r0.items())}
        row['row0_viol'] = [('%s|%s' % k, round(d * 1e3, 2), nm) for k, d, nm in v_r0]
        # raise: straight joint-space line carry -> row 0 (pitch changed to -0.08 at the start: reported separately)
        path = interp_path((RC.CARRY_ARM, RC.CARRY_WAIST), (RC.ROW0_ARM, RC.ROW0_WAIST), RC.CARRY_PITCH, RC.PITCH_FIXED)
        worst = {}
        viol_first = None
        for i, a in enumerate(path):
            arm, waist, pitch = state_vec(a)
            C.set_state(base, arm, waist, pitch)
            best, viol = C.evaluate()
            for k, v in best.items():
                if k not in worst or v[0] < worst[k][0]:
                    worst[k] = (v[0], i, v[1])
            if viol and viol_first is None:
                viol_first = dict(sample=i, t_frac=round(i / (len(path) - 1), 3), viol=[('%s|%s' % k, round(d * 1e3, 2), nm) for k, d, nm in viol])
        row['raise_samples'] = len(path)
        row['raise_min_mm'] = {'%s|%s' % k: [round(v[0] * 1e3, 2), v[1], v[2]] for k, v in sorted(worst.items())}
        row['raise_first_viol'] = viol_first
        # step-in: row-0 posture held, base from (-r, yaw 0) to (-0.40, yaw 20 deg)
        steps = []
        for s in np.linspace(0, 1, 21):
            x = -r + s * (-0.40 + r); yaw = math.radians(20.0) * s
            C.set_state(base_at(x, 0.0, yaw), RC.ROW0_ARM, RC.ROW0_WAIST, RC.PITCH_FIXED)
            best, viol = C.evaluate()
            steps.append(dict(s=round(float(s), 3), x=round(float(x), 3), yaw_deg=round(math.degrees(yaw), 2),
                              min_mm={'%s|%s' % k: round(v[0] * 1e3, 2) for k, v in best.items() if k in RACK_PAIRS},
                              viol=[('%s|%s' % k, round(d * 1e3, 2)) for k, d, nm in viol]))
        row['stepin'] = steps
        row['stepin_min_rack_mm'] = min(min(st['min_mm'].values()) for st in steps if st['min_mm'])
        row['sec'] = round(time.time() - t0, 1)
        res['rows'].append(row)
        print('range', r, 'start viol', row['start_viol'], 'row0 viol', row['row0_viol'][:4],
              'raise first viol', (viol_first or {}).get('sample'), 'sec', row['sec'], flush=True)
        json.dump(res, open(out_path, 'w'), indent=1, default=float)
    print('wrote', out_path)

if __name__ == '__main__':
    ranges = [float(x) for x in sys.argv[1].split(',')]
    main(ranges, sys.argv[2])
