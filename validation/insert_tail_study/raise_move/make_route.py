"""Write the timed raise route (E4-style keys) from raise_move.plan, after checking its rate limits and its equality with
the planner run (alt_sync_slow). Scratch output only: argv[1] = output npz path."""
import os, sys, numpy as np
import raise_core as RC
import raise_move as RM
from step1_sweep import base_at

def main(out):
    start9 = np.concatenate([RC.CARRY_ARM, RC.CARRY_WAIST]); goal9 = np.concatenate([RC.ROW0_ARM, RC.ROW0_WAIST])
    o = RM.raise_move(start9, goal9, pitch0=RC.CARRY_PITCH)
    t, P, pit = o['t_s'], o['path'], o['pitch']
    dt = RM.DT
    v = np.diff(P, axis=0) / dt
    a = np.diff(v, axis=0) / dt
    chk = dict(arm_vel_max=float(np.abs(v[:, :7]).max()), arm_acc_max=float(np.abs(a[:, :7]).max()),
               waist_vel_max=float(np.abs(v[:, 7:9]).max()), pitch_vel_max=float(np.abs(np.diff(pit)).max() / dt),
               step_max=float(np.abs(np.diff(P, axis=0)).max()), end_vel=float(np.abs(v[-1]).max()), start_vel=float(np.abs(v[0]).max()))
    print('rate checks', {k: round(x, 4) for k, x in chk.items()})
    ref = np.load(os.environ['RAISE_REF_NPZ'])     # planner run written by plan_raise.py (scratch)
    n = min(len(ref['t']), len(t))
    print('max diff vs planner run (rad)', float(np.abs(ref['q'][:n] - P[:n]).max()), 'rows', len(t), len(ref['t']))
    base = base_at(-0.40, 0.0, 0.0)
    cols = np.array(RM.ARM_COLUMNS)
    np.savez(out, path=P, t_s=t, pitch=pit, base=base, columns=cols,
             frame_note=np.array('raise route (free space, offline). Rows run from the carry posture (walk row 488 of ctl-s9312-off; arm and waist) to route E4 row 0. '
                                 'Columns: right arm 7 joints (shoulder pitch, roll, yaw, elbow, wrist roll, wrist pitch, wrist yaw) then waist yaw, waist roll. '
                                 'Waist pitch is NOT in path: it is in pitch (quintic from the carry value %.5f to -0.08 over the first %.3f s, then -0.08; the pitch ramp is its own section, at most 0.05 rad/s, followed by a 2 s rest before any arm motion). '
                                 'Base: pelvis x -0.40, y 0, z 0.78, yaw 0 (the raise is done at range 0.40 m, then the base steps to x -0.40 yaw 20 deg with the arm at row 0). '
                                 'Fingers: fixed grip (GRIP_QPOS), not in this file.' % (RC.CARRY_PITCH, RM.seg_T(RC.PITCH_FIXED - RC.CARRY_PITCH, RM.PITCH_V))),
             notes=np.array('sync_slow: quintic per joint; pitch ramp 0.05 rad/s, then 2 s rest, then the main move (7.61 s); total %.2f s; limits: arm 1.0 rad/s and 5 rad/s^2, waist yaw/roll 0.1 rad/s, pitch 0.05 rad/s, step <= 0.01 rad. '
                            'Route row 0 (E4) is the last row. Clearance, grip moment and balance are in RAISE_NOTES.md. Arm-to-torso 5 mm rule (project rule): minimum 5.22 mm at row 0 (shoulder roll link), reserve 0.22 mm, which 0.33 deg of shoulder roll error would use up. '
                            'Not a balance or slip result: kinematic, quasi-static.' % t[-1]))
    print('wrote', out, 'T', t[-1], 'rows', len(t))

if __name__ == '__main__':
    main(sys.argv[1])
