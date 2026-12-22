"""Drivers for plan_tree: validate | test | run. Writes JSON to WORK_DIR. Usage:
  drive.py validate N
  drive.py test  X Y YAW ROLL NPZ_DIR_OR_FILE MAX_NODES MAX_TIME BARRIER(0|1) SEED
  drive.py run   X Y YAW ROLL NPZ_FILE MAX_NODES MAX_TIME SEED"""
import os, sys, json, time
ARGV = list(sys.argv)   # yaw9 header overwrites sys.argv on import
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import insert_tree_plan as P
from insert_tree_plan import *   # noqa

WORK = os.environ['WORK_DIR']


def load_arms(npz):
    z = np.load(npz)
    by = {}
    for k, a in zip(z['knot'], z['arm']):
        by.setdefault(int(k), []).append(np.asarray(a, float))
    return by


def slow_state(base7, q8, roll):
    """Reference clearances from the existing helpers (TC.sample_minima and dist5), mm."""
    q = np.zeros(50)
    q[:7] = base7; q[7:50] = BG
    q[19], q[20], q[21] = q8[7], roll, PITCH
    q[36:43] = q8[:7]
    mm = TC.sample_minima(np.asarray(base7, float), q, S.INH)
    d = {k: mm[k][0] * 1e3 for k in ('part_rack', 'hand_rack', 'wrist_rack', 'robot_rack', 'part_robot')}
    d['arm_body'] = float(dist5.min_dist(q)[0]) * 1e3
    d['pair'] = {k: '%s|%s' % (mm[k][1], mm[k][2]) for k in ('part_rack', 'hand_rack', 'wrist_rack', 'robot_rack', 'part_robot')}
    ok = (d['part_rack'] >= 3 and d['hand_rack'] >= 3 and d['wrist_rack'] >= 3 and d['robot_rack'] >= 3
          and d['part_robot'] >= 5 and d['arm_body'] >= 5)
    arm = q8[:7]
    jm = bool(np.all(arm >= LO + JM) and np.all(arm <= HI - JM) and WY_LO <= q8[7] <= WY_HI)
    return bool(ok and jm), d


def mode_validate(n):
    base7 = pelvis_for(-0.40, 0.0, 20.0)
    chk = Checker(base7, -0.20)
    rng = np.random.default_rng(7)
    roots = [(k, q) for k, q, _ in reference_roots(chk, range(14, 25), {}, rng, n_random=30)]
    states = []
    while len(states) < n:
        k, q = roots[rng.integers(len(roots))]
        s = q + rng.standard_normal(8) * rng.choice([0.01, 0.03, 0.1, 0.3])
        s[7] = np.clip(s[7], WY_LO, WY_HI)
        states.append(np.clip(s, LO8 - 0.1, HI8 + 0.1))
    t = time.time(); fast = [chk.check(s)[0] for s in states]; tf = time.time() - t
    t = time.time(); slow, dd, mism, near = [], [], [], []
    for s in states:
        ok, d = slow_state(base7, s, -0.20)
        slow.append(ok); dd.append(d)
    ts = time.time() - t
    mismatch = [i for i in range(n) if fast[i] != slow[i]]
    # largest clearance difference near thresholds (fast value from contacts is not reported when > 6 mm; use slow only)
    # origin agreement between the planner model and the helper model
    s0 = states[0]
    o_chk, _ = chk.part_pose(s0)
    q = np.zeros(50); q[:7] = base7; q[7:50] = BG; q[19], q[20], q[21] = s0[7], -0.20, PITCH; q[36:43] = s0[:7]
    TC.sample_minima(base7, q, S.INH)
    o_tc = TC.D.xpos[TC.M.body(TC.PART).id].copy()
    res = dict(n=n, fast_valid=int(sum(fast)), slow_valid=int(sum(slow)), mismatches=len(mismatch),
               mismatch_examples=[dict(i=i, fast=fast[i], slow=slow[i], slow_d={k: v for k, v in dd[i].items() if k != 'pair'}) for i in mismatch[:10]],
               fast_states_per_s=round(n / tf, 1), slow_states_per_s=round(n / ts, 2),
               part_origin_diff_planner_vs_helper_mm=round(float(np.linalg.norm(o_chk - o_tc)) * 1e3, 3))
    json.dump(res, open(os.path.join(WORK, 'validate_%d.json' % n), 'w'), indent=1)
    print(json.dumps(res, indent=1)[:3000], flush=True)


def front_samples(chk, nkeep, rng, tries=3000):
    o0, R0 = PARTP[0][:3, 3], PARTP[0][:3, :3]
    out = []
    for _ in range(tries):
        if len(out) >= nkeep:
            break
        ang = np.radians([rng.uniform(-60, 60), rng.uniform(-45, 45), rng.uniform(-60, 60)])
        Rs = Rot.from_euler('zyx', ang).as_matrix() @ R0
        p = o0 + np.array([rng.uniform(-0.10, 0.05), rng.uniform(-0.05, 0.05), rng.uniform(-0.15, 0.15)])
        wp, wR = pl._wrist_for_part(Rs, p)
        seeds = [np.r_[LO8[:7] + (HI8[:7] - LO8[:7]) * rng.random(7), rng.uniform(WY_LO, WY_HI)] for _ in range(3)]
        for q8 in ik_seeded(chk, wp, wR, seeds):
            if chk.lead(q8) <= -FRONT_MM * 1e-3:
                out.append(q8)
    return out


def front_roots(chk, rng):
    roots = [q for _, q, _ in reference_roots(chk, range(0, 6), {}, rng, n_random=20)]
    roots = [q for q in roots if chk.lead(q) <= -FRONT_MM * 1e-3]
    return roots + front_samples(chk, 60, rng)


def mode_search(args, barrier):
    x, y, yaw, roll, npz, max_nodes, max_time, seed = args
    base7 = pelvis_for(x, y, yaw)
    chk = Checker(base7, roll, barrier=barrier)
    rng = np.random.default_rng(seed)
    arms = load_arms(npz) if npz.endswith('.npz') else {}
    ta = [q for _, q, _ in reference_roots(chk, range(14, 25), arms, rng, n_random=40)]
    tb = front_roots(chk, rng)
    log = dict(base=[x, y, yaw], roll=roll, barrier=barrier, seed=seed, roots_inside=len(ta), roots_front=len(tb),
               ta_lead_mm=[round(1e3 * chk.lead(q), 1) for q in ta[:20]])
    if not ta or not tb:
        log['result'] = 'no roots'
        return log, None
    found, stats = search(chk, ta, tb, rng, max_nodes, max_time, None)
    log.update(stats)
    log['fail_reasons_top'] = chk.fail.most_common(12)
    log['first_fail'] = chk.first_fail[:10]
    log['result'] = 'found' if found is not None else 'not found in %d valid nodes' % (stats['nodes_inside'] + stats['nodes_front'])
    return log, found


if __name__ == '__main__':
    sys.argv = ARGV
    mode = sys.argv[1]
    if mode == 'validate':
        mode_validate(int(sys.argv[2]))
    elif mode in ('test', 'run'):
        a = sys.argv[2:]
        x, y, yaw, roll = map(float, a[:4])
        npz = a[4]
        if mode == 'test':
            max_nodes, max_time, barrier, seed = int(a[5]), float(a[6]), bool(int(a[7])), int(a[8])
        else:
            max_nodes, max_time, barrier, seed = int(a[5]), float(a[6]), False, int(a[7])
        log, found = mode_search((x, y, yaw, roll, npz, max_nodes, max_time, seed), barrier)
        if found is not None:
            np.save(os.path.join(WORK, 'path_%s_%s_%s_%d_%d.npy' % (mode, a[0], a[1], int(barrier), seed)), found)
        tag = '%s_x%s_y%s_yaw%s_r%s_b%d_s%d' % (mode, a[0], a[1], a[2], a[3], int(barrier), seed)
        json.dump(log, open(os.path.join(WORK, tag + '.json'), 'w'), indent=1, default=str)
        print(json.dumps(log, indent=1, default=str)[:4000], flush=True)
