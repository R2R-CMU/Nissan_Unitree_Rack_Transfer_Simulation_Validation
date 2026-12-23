"""Raise plan: carry posture -> row 0 (route E4), free space, offline. Alternatives differ in ordering and duration.
Joint profile: quintic (zero velocity and acceleration at both ends) per joint, with a common duration per segment set
by the limits: arm 1.0 rad/s and 5 rad/s^2, waist yaw/roll 0.1 rad/s. The waist pitch is ramped first (0.1 rad/s) because
the carry posture has pitch ~0 and row 0 has -0.08. Checks at dt = 0.01 s.
usage: plan_raise.py ALT_NAME OUT_JSON"""
import sys, json, math, time
import numpy as np
import mujoco as mj
import raise_core as RC
import raise_eval as RE
from step1_sweep import base_at

DT = 0.01
ARM_V, ARM_A, WAIST_V = 1.0, 5.0, 0.1
PITCH_V, REST_S = 0.05, 2.0      # pitch ramp at most 0.05 rad/s, then 2 s rest before the arm moves
PITCH0, PITCH1 = RC.CARRY_PITCH, RC.PITCH_FIXED

def quintic(q0, q1, T, t):
    """Position of a quintic from q0 to q1 over [0, T], zero velocity and acceleration at both ends."""
    s = np.clip(t / T, 0, 1)
    return q0 + (q1 - q0) * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)

def seg_duration(delta, v_lim, a_lim=None):
    """Minimum duration for a quintic of step |delta|: peak velocity 1.875|d|/T <= v_lim; peak acc 5.774|d|/T^2 <= a_lim."""
    T = 1.875 * abs(delta) / v_lim
    if a_lim:
        T = max(T, math.sqrt(5.774 * abs(delta) / a_lim))
    return T

START_A0 = None   # optional override: 9-vector (arm7, waist yaw, waist roll) of the start posture

def _A0():
    return np.concatenate([RC.CARRY_ARM, RC.CARRY_WAIST]) if START_A0 is None else np.asarray(START_A0, float)

def segments(alt):
    """Return list of segments (t_start, duration, joint_index_list, start_vals, end_vals). Joints: 0..6 arm, 7 waist yaw,
    8 waist roll. Pitch ramp is a separate first segment handled outside."""
    A0 = _A0(); A1 = np.concatenate([RC.ROW0_ARM, RC.ROW0_WAIST])
    D = A1 - A0
    arm_idx = list(range(7)); waist_idx = [7, 8]
    T_wrist = max(seg_duration(D[i], ARM_V, ARM_A) for i in (4, 5, 6))
    T_lift = max([seg_duration(D[i], ARM_V, ARM_A) for i in (0, 1, 2, 3)] + [seg_duration(D[7], WAIST_V), seg_duration(D[8], WAIST_V)])
    T_sync = max(
        [seg_duration(D[i], ARM_V, ARM_A) for i in arm_idx] + [seg_duration(D[7], WAIST_V), seg_duration(D[8], WAIST_V)])
    segs = []
    PITCH_T = seg_duration(PITCH1 - PITCH0, PITCH_V)
    t = PITCH_T + REST_S
    if alt == 'sync':
        segs.append((t, T_sync, list(range(9)), A0, A1)); 
    elif alt == 'sync_slow':
        segs.append((t, 2.0 * T_sync, list(range(9)), A0, A1))
    elif alt == 'wrist_first':
        mid = A0.copy(); mid[4:7] = A1[4:7]
        segs.append((t, T_wrist, [4, 5, 6], A0, mid))
        t2 = t + T_wrist
        segs.append((t2, T_lift, [0, 1, 2, 3, 7, 8], mid, A1))
    elif alt == 'lift_first':
        mid = A0.copy(); mid[0:4] = A1[0:4]; mid[7:9] = A1[7:9]
        segs.append((t, T_lift, [0, 1, 2, 3, 7, 8], A0, mid))
        t2 = t + T_lift
        segs.append((t2, T_wrist, [4, 5, 6], mid, A1))
    else:
        raise ValueError(alt)
    return PITCH_T, segs

def profile(alt, dt=DT):
    """Sample times, joint values (N x 9), pitch (N) for the alternative."""
    PT, segs = segments(alt)
    A0 = _A0()
    t_end = max(ts + T for ts, T, *_ in segs)
    times = np.arange(0, t_end + 1e-9, dt)
    Q = np.tile(A0, (len(times), 1))
    for k, t in enumerate(times):
        pitch_s = min(t / PT, 1.0)
        for ts, T, idx, v0, v1 in segs:
            if t < ts:
                # before this segment: value is the start value of the segment
                for i in idx:
                    Q[k, i] = v0[i]
            elif t <= ts + T:
                for i in idx:
                    Q[k, i] = quintic(v0[i], v1[i], T, t - ts)
            else:
                for i in idx:
                    Q[k, i] = v1[i]
        # a joint that is not in a segment and not yet reached keeps its carry value, handled above by v0 == A0
    # fix: joints of segments that have finished must hold their final value
    for ts, T, idx, v0, v1 in segs:
        after = times > ts + T
        for i in idx:
            Q[after, i] = v1[i]
    pitch = quintic(PITCH0, PITCH1, PT, times)     # quintic: no acceleration impulse at the ends
    return times, Q, pitch, dict(pitch_s=PT, segments=[(round(ts, 3), round(T, 3), idx) for ts, T, idx, *_ in segs])

def run(alt, C=None, base=None, dt=DT, grip_h=None, start=None, inh_T=None):
    global START_A0
    START_A0 = start
    C = C or RC.Clearance()
    base = base_at(-0.40, 0.0, 0.0) if base is None else base
    times, Q, pitch, info = profile(alt, dt)
    if grip_h is None:
        grip_h, _ = RE.grip_point(C, base)
    else:
        pass
    hull = RE.support_hull(C)
    res = dict(alt=alt, dt=dt, n=len(times), T_total=float(times[-1]), info=info)
    C.hand_hist = []; pos_hist = []; rot_hist = []
    worst = {}; viol_first = None; bal = []; margins = []
    for k in range(len(times)):
        C.set_state(base, Q[k, :7], Q[k, 7:9], pitch[k], part_T=inh_T)
        C.hand_hist.append(C.T_hand.copy())
        pos_hist.append(C.d.xipos[C.part].copy()); rot_hist.append(C.d.ximat[C.part].reshape(3, 3).copy())
        best, viol = C.evaluate()
        for key, v in best.items():
            if key not in worst or v[0] < worst[key][0]:
                worst[key] = (v[0], round(float(times[k]), 3), v[1])
        if viol and viol_first is None:
            viol_first = dict(t=round(float(times[k]), 3), viol=[('%s|%s' % kk, round(dd * 1e3, 2), nm) for kk, dd, nm in viol])
        com, _ = RE.robot_com(C)
        bal.append(com)
        margins.append(RE.hull_margin(hull, com[:2]))
    # joint limits and rates
    lo = np.array([C.m.jnt_range[C.m.joint(n).id][0] for n in RC.ARM_JOINTS])
    hi = np.array([C.m.jnt_range[C.m.joint(n).id][1] for n in RC.ARM_JOINTS])
    arm = Q[:, :7]
    limit_margin = float(min(np.min(arm - lo), np.min(hi - arm)))
    v = np.diff(Q, axis=0) / dt
    a = np.diff(v, axis=0) / dt
    res['max_arm_vel'] = float(np.max(np.abs(v[:, :7])))
    res['max_arm_acc'] = float(np.max(np.abs(a[:, :7])))
    res['max_waist_vel'] = float(np.max(np.abs(v[:, 7:9])))
    res['max_pitch_vel'] = float(np.max(np.abs(np.diff(pitch)) / dt))
    res['max_step_rad'] = float(np.max(np.abs(np.diff(Q, axis=0)))) if len(Q) > 1 else 0
    res['limit_margin_min_rad'] = limit_margin
    res['clearance_worst'] = {'%s|%s' % kk: dict(min_mm=round(vv[0] * 1e3, 2), t=vv[1], pair=vv[2]) for kk, vv in sorted(worst.items())}
    res['first_violation'] = viol_first
    res['com_xy_shift_mm'] = [round(float((np.array(bal)[:, 0].max() - np.array(bal)[0, 0]) * 1e3), 1),
                              round(float((np.array(bal)[:, 0].min() - np.array(bal)[0, 0]) * 1e3), 1),
                              round(float((np.array(bal)[:, 1].max() - np.array(bal)[0, 1]) * 1e3), 1),
                              round(float((np.array(bal)[:, 1].min() - np.array(bal)[0, 1]) * 1e3), 1)]
    res['hull_margin_min_mm'] = round(float(np.min(margins)) * 1e3, 1)
    res['hull_margin_start_mm'] = round(float(margins[0]) * 1e3, 1)
    M = RE.moment_about_grip(C, grip_h, pos_hist, rot_hist, dt)
    Mn = np.linalg.norm(M, axis=1)
    carry_ref = float(np.linalg.norm(M[0]))
    res['moment_carry_Nm'] = round(carry_ref, 4)
    res['moment_peak_Nm'] = round(float(Mn.max()), 4)
    res['moment_peak_t'] = round(float(times[int(np.argmax(Mn))]), 3)
    res['moment_peak_over_carry'] = round(float(Mn.max() / carry_ref), 3)
    dirs = M / np.maximum(Mn[:, None], 1e-9)
    ang = np.degrees(np.arccos(np.clip(np.sum(dirs[1:] * dirs[:-1], axis=1), -1, 1))) / dt
    res['direction_rate_max_deg_s'] = round(float(ang.max()), 1)
    res['direction_rate_max_t'] = round(float(times[int(np.argmax(ang)) + 1]), 3)
    res['moment_change_Nm'] = round(float(np.max(np.abs(Mn - carry_ref))), 4)
    res['grip_point_wrist_m'] = np.round(grip_h, 4).tolist()
    res['_M'] = M
    return res, times, Q, pitch

if __name__ == '__main__':
    alt, out = sys.argv[1], sys.argv[2]
    t0 = time.time()
    res, times, Q, pitch = run(alt)
    res['sec'] = round(time.time() - t0, 1)
    Mh = res.pop('_M')
    json.dump(res, open(out, 'w'), indent=1, default=float)
    np.savez(out.replace('.json', '.npz'), t=times, q=Q, pitch=pitch, M=Mh)
    print(json.dumps({k: res[k] for k in ['alt', 'T_total', 'max_arm_vel', 'max_arm_acc', 'max_waist_vel', 'max_step_rad', 'limit_margin_min_rad',
                                          'first_violation', 'moment_carry_Nm', 'moment_peak_Nm', 'moment_peak_over_carry', 'direction_rate_max_deg_s',
                                          'hull_margin_min_mm', 'com_xy_shift_mm', 'sec']}, indent=1, default=float))
    print(json.dumps(res['clearance_worst'], indent=0)[:1500])
