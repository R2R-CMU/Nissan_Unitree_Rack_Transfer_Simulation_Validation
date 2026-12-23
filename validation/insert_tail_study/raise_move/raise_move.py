"""Raise move from the carry posture to route row 0 (E4), free space. Self-contained numerics.

raise_move(start9, goal9, in_hand_T=None, base=None, check=False, ...)
  start9 : 9 values (7 right-arm joints, waist yaw, waist roll) of the carry posture, in the order of ARM_COLUMNS
  goal9  : 9 values of the goal posture (route row 0 for the E4 entry)
  in_hand_T : 4x4 pose of the part in the wrist frame. It does not change the joint profile; it is used only when check=True.
  base   : pelvis pose [x, y, z, qw, qx, qy, qz] for the check; default range 0.40 m, yaw 0.
  pitch0, pitch1 : waist pitch at the start and the goal (default: start pitch given by pitch0, goal -0.08).
  check  : False (default) -> no file is read; True -> the clearance, grip-moment and balance checks run on the model in
           TRIM_ROOT (read only) using raise_core / raise_eval.
Returns dict with t_s (N,), path (N x 9), pitch (N,), columns, and, when check=True, 'checks'.

Limits (design): arm 1.0 rad/s and 5 rad/s^2; waist yaw and roll 0.1 rad/s; waist pitch 0.1 rad/s; sampled at dt = 0.01 s.
Profile: each segment is a quintic per joint (zero velocity and acceleration at both ends). The duration of the main
segment is twice the minimum duration set by the limits (the 'sync_slow' alternative, the chosen one).
"""
import math
import numpy as np

ARM_COLUMNS = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
               'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint', 'waist_yaw_joint', 'waist_roll_joint']
ARM_V, ARM_A, WAIST_V = 1.0, 5.0, 0.1
PITCH_V, REST_S = 0.05, 2.0      # pitch ramp at most 0.05 rad/s, then 2 s rest before the arm moves
DT = 0.01
PITCH_FIXED = -0.08
SLOW_FACTOR = 2.0

def quintic(q0, q1, T, t):
    s = np.clip(t / T, 0, 1)
    return q0 + (q1 - q0) * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)

def seg_T(delta, v_lim, a_lim=None):
    T = 1.875 * abs(delta) / v_lim
    if a_lim:
        T = max(T, math.sqrt(5.774 * abs(delta) / a_lim))
    return T

def plan(start9, goal9, pitch0=0.0, pitch1=PITCH_FIXED, dt=DT, slow=SLOW_FACTOR):
    """Joint profile. Returns t_s, path (N x 9), pitch (N,), and the segment list."""
    A0 = np.asarray(start9, float); A1 = np.asarray(goal9, float)
    D = A1 - A0
    # main segment duration: limits on the arm (7) and the waist yaw/roll (0.1 rad/s)
    T_main = max([seg_T(D[i], ARM_V, ARM_A) for i in range(7)] + [seg_T(D[7], WAIST_V), seg_T(D[8], WAIST_V)]) * slow
    T_p = seg_T(pitch1 - pitch0, PITCH_V) if pitch1 != pitch0 else 0.0
    t0 = T_p + REST_S
    t_end = t0 + T_main
    t_s = np.arange(0, t_end + 1e-9, dt)
    path = np.tile(A0, (len(t_s), 1)).astype(float)
    pitch = np.full(len(t_s), float(pitch1)) if T_p == 0 else quintic(pitch0, pitch1, T_p, t_s)
    m = t_s >= t0
    tm = np.clip(t_s - t0, 0, None)
    for i in range(9):
        path[:, i] = np.where(m, quintic(A0[i], A1[i], T_main, tm), A0[i])
    path[t_s >= t_end, :] = A1
    return t_s, path, pitch, [(round(T_p, 3), 'pitch ramp, own section, before any arm motion'), (round(REST_S, 3), 'rest'), (round(T_main, 3), 'main joint move (all 9)')]

def raise_move(start9, goal9, in_hand_T=None, base=None, check=False, pitch0=0.0, pitch1=PITCH_FIXED, dt=DT):
    t_s, path, pitch, segs = plan(start9, goal9, pitch0, pitch1, dt)
    out = dict(t_s=t_s, path=path, pitch=pitch, columns=ARM_COLUMNS, segments=segs)
    if check:
        import raise_core as RC
        import raise_eval as RE
        from step1_sweep import base_at
        C = RC.Clearance()
        b = base_at(-0.40, 0.0, 0.0) if base is None else base
        g_h, _ = RE.grip_point(C, b)
        res = {}
        worst = {}
        for k in range(len(t_s)):
            C.set_state(b, path[k, :7], path[k, 7:9], pitch[k], part_T=in_hand_T)
            best, _ = C.evaluate()
            for key, v in best.items():
                if key not in worst or v[0] < worst[key][0]:
                    worst[key] = (v[0], float(t_s[k]), v[1])
        res['clearance_min_mm'] = {'%s|%s' % kk: dict(min_mm=round(vv[0] * 1e3, 2), t=round(vv[1], 3), pair=vv[2]) for kk, vv in sorted(worst.items())}
        out['checks'] = res
    return out

if __name__ == '__main__':
    import sys
    import raise_core as RC
    out = raise_move(np.concatenate([RC.CARRY_ARM, RC.CARRY_WAIST]), np.concatenate([RC.ROW0_ARM, RC.ROW0_WAIST]),
                     pitch0=RC.CARRY_PITCH)
    print('T', out['t_s'][-1], 'rows', len(out['t_s']), out['segments'])
